"""Reactive XY velocity selection using local relative positions and velocities."""

import math


def safe_velocity(
    name, position, velocity, preferred, neighbors, dt, config, admissible
):
    speed_cap = config["max_speed"]
    clearance = 2 * config["robot_radius"] + config["safety_margin"]
    horizon = max(dt, config["avoidance_horizon"])
    contacts = []
    for n in neighbors:
        if n["name"] == name:
            continue
        dx, dy = n["position"][0] - position[0], n["position"][1] - position[1]
        distance = math.hypot(dx, dy)
        relative_speed_bound = max(speed_cap, math.hypot(*velocity)) + max(
            speed_cap, math.hypot(*n["velocity"])
        )
        step_range = clearance + dt * relative_speed_bound
        if distance > max(config["neighbor_range"], step_range):
            continue
        if distance:
            nx, ny = dx / distance, dy / distance
        else:
            nx, ny = (1 if name < n["name"] else -1), 0
        contacts.append((dx, dy, nx, ny, distance, *n["velocity"]))

    def assess(v):
        recovery = 0.0
        for dx, dy, nx, ny, d, vx, vy in contacts:
            radial = v[0] * nx + v[1] * ny
            if d < clearance - 1e-8:
                # In an initially overlapped safety envelope select outward
                # velocities on each robot, independent of its task heading.
                if radial > 1e-9:
                    return None
                recovery += -radial
                continue
            # Each peer takes at most half of the remaining radial gap per
            # update. This bound also applies while both peers change command.
            if radial > max(0, (d - clearance) / (2 * dt)) + 1e-9:
                return None
            rx, ry = v[0] - vx, v[1] - vy
            denom = rx * rx + ry * ry
            t = min(horizon, max(0, (dx * rx + dy * ry) / denom)) if denom else 0.0
            if math.hypot(dx - t * rx, dy - t * ry) < clearance - 1e-8:
                return None
        return recovery

    close = any(c[4] < clearance - 1e-8 for c in contacts)
    if not close and admissible(preferred) and assess(preferred) is not None:
        return list(preferred)
    target_speed = math.hypot(*preferred)
    theta = math.atan2(preferred[1], preferred[0])
    choices = [(0.0, 0.0)]
    for scale in (1.0, 0.7, 0.4, 0.15):
        speed = (
            speed_cap * scale if close else max(target_speed, speed_cap * 0.4) * scale
        )
        for i in range(24):
            a = theta + i * math.pi / 12
            choices.append((speed * math.cos(a), speed * math.sin(a)))
    best, score = (0.0, 0.0), math.inf
    for v in choices:
        if not admissible(v):
            continue
        recovery = assess(v)
        if recovery is None:
            continue
        # A common starboard tie-breaker makes opposite headings pass on
        # opposite sides of the line joining the two vehicles.
        lateral = math.cos(theta) * v[1] - math.sin(theta) * v[0]
        loss = (
            math.dist(v, preferred) ** 2
            + 0.07 * (math.hypot(*v) - target_speed) ** 2
            - 0.08 * speed_cap * lateral
            - 4 * speed_cap * recovery
        )
        if loss < score:
            best, score = v, loss
    return list(best)
