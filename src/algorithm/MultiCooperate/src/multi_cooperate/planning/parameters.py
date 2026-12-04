from multi_cooperate.regions.geometry import number


def check_planning(params):
    if not isinstance(params, dict):
        raise ValueError("planning must be a parameter dictionary")
    for key in (
        "sw",
        "turn_radius",
        "sample_step",
        "coverage_speed",
        "transit_speed",
        "resolution",
    ):
        if not number(params.get(key)) or params[key] <= 0:
            raise ValueError("positive finite planning parameter required: " + key)
    if not number(params.get("overlap")) or not 0 <= params["overlap"] < 1:
        raise ValueError("overlap must be in [0,1)")
