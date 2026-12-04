from multi_cooperate.regions.geometry import number, inside


def check_pose(pose, bounds, depth):
    if (
        not isinstance(pose, (tuple, list))
        or len(pose) != 4
        or not all(map(number, pose))
        or not inside(pose, bounds)
        or abs(pose[2] - depth) > 1e-8
    ):
        raise ValueError("pose must lie within bounds at planning depth")


def check_formation(robots, rendezvous, bounds, depth):
    names = set()
    for robot in robots:
        name = robot["name"]
        if (
            not isinstance(name, str)
            or not name
            or name in names
            or not robot.get("role")
        ):
            raise ValueError("invalid or duplicate robot")
        names.add(name)
        check_pose(robot["pose"], bounds, depth)
    ids = set()
    for dock in rendezvous:
        if dock["id"] in ids or set(dock["poses"]) != names:
            raise ValueError("rendezvous requires unique ID and a pose per robot")
        ids.add(dock["id"])
        for pose in dock["poses"].values():
            check_pose(pose, bounds, depth)
    if not names or not ids:
        raise ValueError("robots and rendezvous required")
