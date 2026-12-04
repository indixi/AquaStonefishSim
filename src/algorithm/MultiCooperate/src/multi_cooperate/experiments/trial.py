import random

from multi_cooperate.scene.storage import validate_scene


def sample_trial(scene, seed, trial_id):
    validate_scene(scene)
    if type(seed) is not int:
        raise ValueError("integer trial seed required")
    regions = scene["regions"]
    target = random.Random(seed).choices(
        regions, weights=[r["probability"] for r in regions]
    )[0]
    return dict(
        scene_id=scene["scene_id"],
        seed=seed,
        trial_id=trial_id,
        target_region_id=target["id"],
    )
