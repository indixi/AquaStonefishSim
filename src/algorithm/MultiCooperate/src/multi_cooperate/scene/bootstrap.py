"""Synchronous launch preparation, independent of ROS."""
import json
from pathlib import Path
import yaml
from multi_cooperate.scene.generator import generate_scene
from multi_cooperate.scene.storage import load_scene, save_scene
from multi_cooperate.scene.stonefish_scene import build_preview
from multi_cooperate.experiments.trial import sample_trial

def prepare_preview(config_dir,aquaflow_path,scene_file,scenario_file,trial_file,trial_seed=100,trial_id="1",dynamic=False):
    config_dir=Path(config_dir)
    scene_file,scenario_file,trial_file=map(Path,(scene_file,scenario_file,trial_file))
    if len({p.resolve() for p in (scene_file,scenario_file,trial_file)})!=3:
        raise ValueError("scene, scenario and trial must use distinct files")
    if scene_file.exists():
        scene=load_scene(scene_file)
    else:
        def read(name):
            return yaml.safe_load((config_dir/(name+".yaml")).read_text(encoding="utf-8"))
        scene=generate_scene(read("scene"),read("robots"),read("rendezvous"),read("planning"))
        save_scene(scene,scene_file)
    if trial_file.exists():
        trial=json.loads(trial_file.read_text(encoding="utf-8"))
        if (not isinstance(trial,dict) or trial.get("scene_id")!=scene["scene_id"]
                or type(trial.get("target_region_id")) is not int
                or trial["target_region_id"] not in {r["id"] for r in scene["regions"]}):
            raise ValueError("existing trial is invalid or belongs to another scene; choose a new trial_file")
    else:
        trial=sample_trial(scene,trial_seed,trial_id)
        trial_file.parent.mkdir(parents=True,exist_ok=True)
        # Never silently replace an experiment that already exists.
        with trial_file.open("x",encoding="utf-8") as stream:
            json.dump(trial,stream,ensure_ascii=False,indent=2)
            stream.write("\n")
    # SCN is derived data: regenerate from the reused shared scene so it cannot
    # become stale after choosing a different scene_file or updating the template.
    build_preview(scene,aquaflow_path,scenario_file,dynamic=dynamic)
    return scene["scene_id"]
