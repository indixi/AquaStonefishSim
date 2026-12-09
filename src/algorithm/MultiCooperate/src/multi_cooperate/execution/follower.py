"""Odometry-driven, local kinematic controller for a holonomic ROV."""

import math

from multi_cooperate.execution.avoidance import safe_velocity
from multi_cooperate.planning.local import plan_robot
from multi_cooperate.planning.transit import ConvexObstacle, route_transit
from multi_cooperate.regions.geometry import inside, number


DEFAULTS = dict(
    waypoint_tolerance=0.10,
    position_tolerance=0.12,
    yaw_tolerance=0.12,
    depth_tolerance=0.10,
    lookahead=0.25,
    position_gain=1.0,
    depth_gain=1.0,
    yaw_gain=1.5,
    max_vertical_speed=0.2,
    max_yaw_rate=0.5,
    robot_radius=0.25,
    safety_margin=0.15,
    avoidance_horizon=2.0,
    neighbor_range=3.0,
    max_speed=0.5,
)


def clipped(value, cap):
    return max(-cap, min(cap, value))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def distance_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    norm2 = dx * dx + dy * dy
    t = (
        max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / norm2))
        if norm2
        else 0
    )
    return math.dist(p, [a[0] + t * dx, a[1] + t * dy])


class RouteExecutor:
    def __init__(self, scene, name, decision, start_pose, config):
        if not isinstance(config, dict) or set(config) - set(DEFAULTS):
            raise ValueError("unknown local executor configuration")
        self.cfg = dict(DEFAULTS, **config)
        for k, v in self.cfg.items():
            if not number(v) or (v < 0 if k == "safety_margin" else v <= 0):
                raise ValueError("invalid executor parameter " + k)
        if (
            self.cfg["neighbor_range"]
            <= 2 * self.cfg["robot_radius"] + self.cfg["safety_margin"]
        ):
            raise ValueError("neighbor_range must exceed required pair separation")
        self.scene = scene
        self.name = name
        self.plan = plan_robot(scene, name, decision, start_pose)
        self.dock = next(
            d for d in scene["rendezvous"] if d["id"] == decision["rendezvous_id"]
        )["poses"][name]
        self.obstacles = [ConvexObstacle(r["vertices"]) for r in scene["regions"]]
        self.sections = []
        for i, t in enumerate(self.plan["transit"]):
            self.sections.append(("transit", t["points"]))
            if i < len(self.plan["coverage"]):
                self.sections.append(("coverage", self.plan["coverage"][i]["points"]))
        self.section = 0
        self.point = 1 if len(self.sections[0][1]) > 1 else 0
        self.stable = 0
        self.last_z = None
        self.last_yaw = None
        self.detour = []
        self.stalled = 0.0

    def _stationary_detour(self, xy, target, neighbors, phase):
        """Reconnect to the current waypoint around locally observed stationary peers."""
        radius = 2 * self.cfg["robot_radius"] + self.cfg["safety_margin"]
        peers = []
        for n in neighbors:
            center = n["position"]
            distance = math.dist(xy, center)
            if (
                n["name"] == self.name
                or math.hypot(*n["velocity"]) >= 0.08
                or not radius + 1e-4 < distance <= self.cfg["neighbor_range"]
            ):
                continue
            if math.dist(target, center) <= radius:
                return []
            # Keep the current odometry and target outside the expanded disc.
            outer = min(
                (radius + 0.1) / math.cos(math.pi / 24),
                distance - 0.0001,
                math.dist(target, center) - 0.0001,
            )
            peers.append(
                dict(
                    vertices=[
                        [
                            center[0] + outer * math.cos(i * math.pi / 12),
                            center[1] + outer * math.sin(i * math.pi / 12),
                        ]
                        for i in range(24)
                    ]
                )
            )
        if not peers:
            return []
        regions = self.scene["regions"] if phase == "transit" else []
        resolution = self.scene["planning"]["resolution"]
        # Between two berthed peers the initial grid can have no visible
        # connection to odometry. A half-cell grid can resolve that exit.
        for spacing in (resolution, resolution / 2):
            try:
                path = route_transit(xy, target, regions + peers, self.scene["bounds"], spacing)
            except ValueError:
                continue
            return path[1:-1]
        return []

    def _clear(self, a, b, points, index):
        for o in self.obstacles:
            if not o.intersects(a, b):
                continue
            # Only the planned first/last access edge may enter its own region.
            # Boundary portals are just 1e-8 m outside the polygon: requiring
            # numerical collinearity here would prevent handoff under normal
            # odometry/tracking error. Use the same tolerance as waypoint
            # arrival, bounded to this access segment (including its ends).
            own_start = index == 1 and o.intersects(points[0], points[0])
            own_end = index == len(points) - 1 and o.intersects(points[-1], points[-1])
            if own_start or own_end:
                p, q = points[max(0, index - 1)], points[index]
                if max(distance_to_segment(x, p, q) for x in (a, b)) <= self.cfg["waypoint_tolerance"]:
                    continue
            return False
        return True

    def _track(self, xy):
        tol = self.cfg["waypoint_tolerance"]
        while self.section < len(self.sections):
            phase, points = self.sections[self.section]
            i = self.point
            if math.dist(xy, points[i]) <= tol:
                if i == len(points) - 1 and (
                    phase == "coverage" or self._clear(xy, points[i], points, i)
                ):
                    self.section += 1
                    if self.section < len(self.sections):
                        self.point = min(1, len(self.sections[self.section][1]) - 1)
                    continue
                if i + 1 < len(points) and (
                    phase == "coverage" or self._clear(xy, points[i + 1], points, i + 1)
                ):
                    self.point += 1
                    continue
            if phase == "transit" and not self._clear(xy, points[i], points, i):
                # A peer-induced detour or tracking error can hide the next
                # corner. Reconnect from odometry to this section's endpoint.
                points = route_transit(
                    xy,
                    points[-1],
                    self.scene["regions"],
                    self.scene["bounds"],
                    self.scene["planning"]["resolution"],
                )
                self.sections[self.section] = phase, points
                self.point = min(1, len(points) - 1)
                continue
            target = points[i]
            if phase == "coverage":
                # Progress is advanced only by visiting consecutive samples.
                # Looking ahead smooths heading but cannot advance the index.
                arc = math.dist(xy, target)
                for j in range(i + 1, len(points)):
                    arc += math.dist(points[j - 1], points[j])
                    if arc > min(self.cfg["lookahead"], tol * 1.4):
                        break
                    target = points[j]
            return phase, target
        return "docking", self.dock[:2]

    def update(self, pose, velocity, neighbors, dt):
        if (
            len(pose) != 4
            or len(velocity) != 2
            or not all(map(number, [*pose, *velocity, dt]))
            or dt <= 0
        ):
            raise ValueError("finite pose, planar velocity and positive dt required")
        for n in neighbors:
            if (
                not isinstance(n, dict)
                or not isinstance(n.get("name"), str)
                or len(n.get("position", ())) != 2
                or len(n.get("velocity", ())) != 2
                or not all(map(number, [*n["position"], *n["velocity"]]))
            ):
                raise ValueError("invalid local neighbor observation")
        xy = list(pose[:2])
        while (
            self.detour
            and math.dist(xy, self.detour[0]) <= self.cfg["waypoint_tolerance"] * 0.4
        ):
            self.detour.pop(0)
        if self.detour:
            phase = (
                self.sections[self.section][0]
                if self.section < len(self.sections)
                else "docking"
            )
            target = self.detour[0]
        else:
            phase, target = self._track(xy)
        dx, dy = target[0] - xy[0], target[1] - xy[1]
        dist = math.hypot(dx, dy)
        cfg = self.cfg
        speed = min(
            cfg["max_speed"],
            self.scene["planning"][
                "coverage_speed" if phase == "coverage" else "transit_speed"
            ],
        )
        if phase == "docking":
            speed = min(speed, dist * cfg["position_gain"])
        scale = min(1 / dt, speed / dist) if dist else 0.0
        preferred = [dx * scale, dy * scale]

        def admissible(v):
            q = [xy[0] + dt * v[0], xy[1] + dt * v[1]]
            if not inside(q, self.scene["bounds"]):
                return False
            if phase == "transit":
                return self._clear(xy, q, self.sections[self.section][1], self.point)
            if phase == "docking":
                # Only the docking region (if any) admits station keeping.
                return all(
                    o.intersects(self.dock, self.dock) or not o.intersects(xy, q)
                    for o in self.obstacles
                )
            return True

        vx, vy = safe_velocity(
            self.name, xy, velocity, preferred, neighbors, dt, cfg, admissible
        )
        progress = (vx * dx + vy * dy) / dist if dist else 0.0
        if dist > cfg["waypoint_tolerance"] and progress < 0.03 and neighbors:
            self.stalled += dt
        else:
            self.stalled = 0.0
        if self.stalled >= 1.0:
            if self.detour:
                phase, target = self._track(xy)
            self.detour = self._stationary_detour(xy, target, neighbors, phase)
            self.stalled = 0.0
        heading = (
            self.dock[3]
            if phase == "docking"
            else (math.atan2(dy, dx) if dist else pose[3])
        )
        angle = wrap(heading - pose[3])
        dz = self.dock[2] - pose[2]
        vz = clipped(dz * cfg["depth_gain"], cfg["max_vertical_speed"])
        yaw_rate = clipped(angle * cfg["yaw_gain"], cfg["max_yaw_rate"])
        z_speed = math.inf if self.last_z is None else (pose[2] - self.last_z) / dt
        measured_yaw_rate = (
            math.inf if self.last_yaw is None else wrap(pose[3] - self.last_yaw) / dt
        )
        self.last_z = pose[2]
        self.last_yaw = pose[3]
        settled = (
            phase == "docking"
            and dist <= cfg["position_tolerance"]
            and abs(angle) <= cfg["yaw_tolerance"]
            and abs(dz) <= cfg["depth_tolerance"]
            and math.hypot(*velocity, z_speed) < 0.08
            and abs(measured_yaw_rate) < 0.08
            and math.hypot(vx, vy) < 0.08
        )
        self.stable = self.stable + 1 if settled else 0
        arrived = self.stable >= 3
        return dict(
            velocity=[vx, vy, vz, yaw_rate],
            phase="hold" if arrived else phase,
            arrived=arrived,
        )
