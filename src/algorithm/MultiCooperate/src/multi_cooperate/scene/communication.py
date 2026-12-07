"""Prepare static communication or controllable optical-search scene assets."""
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from multi_cooperate.interfaces import generate_scene,load_scene,save_scene
from multi_cooperate.allocation.fixed import validate_mission
from multi_cooperate.task_encoding.catalog import build_catalog,validate_catalog
from multi_cooperate.task_encoding.codec import TaskCodec
from multi_cooperate.experiments.trial import sample_trial
from .stonefish_scene import build_preview

def prepare_communication(config_dir,mission_file,aquaflow,data_dir,round_id=1,led_illuminance=500.0,exposure_ev=-2.0,
                          dynamic=False,trial_seed=100,trial_id="1",exposure_lock=False,led_radius=.018):
    if type(dynamic) is not bool:raise ValueError("dynamic must be a boolean")
    if type(exposure_lock) is not bool:raise ValueError("exposure_lock must be a boolean")
    if type(led_radius) not in (int,float) or not math.isfinite(led_radius) or led_radius<.01:
        raise ValueError("LED radius must be finite and at least 0.01 metres")
    if type(exposure_ev) not in (int,float) or not math.isfinite(exposure_ev) or not -12<=exposure_ev<=12:
        raise ValueError("camera exposure compensation must be finite EV in [-12,12]")
    if not math.isfinite(led_illuminance) or led_illuminance<=0:raise ValueError("invalid LED illuminance")
    if type(round_id) is not int or not 1<=round_id<=31:raise ValueError("round_id must be 1..31")
    config_dir=Path(config_dir);data_dir=Path(data_dir);aquaflow=Path(aquaflow)
    data_dir.mkdir(parents=True,exist_ok=True)
    scene_path=data_dir/"shared_scene.json";catalog_path=data_dir/"task_catalog.json"
    if scene_path.exists():scene=load_scene(scene_path)
    else:
        def read(name):return yaml.safe_load((config_dir/(name+".yaml")).read_text(encoding="utf-8"))
        scene=generate_scene(*(read(n) for n in ("scene","robots","rendezvous","planning")))
        save_scene(scene,scene_path)
    mission=yaml.safe_load(Path(mission_file).read_text(encoding="utf-8"));validate_mission(scene,mission)
    if round_id not in [r["id"] for r in mission["rounds"]]:raise ValueError("round_id absent from fixed mission")
    expected=build_catalog(scene,mission)
    if catalog_path.exists():
        catalog=json.loads(catalog_path.read_text(encoding="utf-8"));validate_catalog(catalog,scene)
    else:
        catalog=expected
        with catalog_path.open("x",encoding="utf-8") as stream:json.dump(catalog,stream,ensure_ascii=False,indent=2)
    # Preflight every fixed task before creating any ROS node.
    for row in mission["rounds"]:
        for name,visits in row["assignments"].items():
            codec=TaskCodec(catalog,scene,name)
            bits=codec.encode_task(dict(round_id=row["id"],rendezvous_id=row["rendezvous_id"],visits=visits))
            if len(bits)>255:raise ValueError("whole task exceeds 255-bit optical payload")
    if dynamic:
        # Truth is a separate simulation-only file: never insert the sampled
        # target into the shared scene or the task catalog used by planners.
        trial_path=data_dir/"trial.json"
        if trial_path.exists():
            trial=json.loads(trial_path.read_text(encoding="utf-8"))
            if (not isinstance(trial,dict) or trial.get("scene_id")!=scene["scene_id"]
                    or type(trial.get("target_region_id")) is not int
                    or trial["target_region_id"] not in {r["id"] for r in scene["regions"]}):
                raise ValueError("existing trial is invalid or belongs to another scene; choose a new data_dir")
        else:
            trial=sample_trial(scene,trial_seed,trial_id)
            with trial_path.open("x",encoding="utf-8") as stream:
                json.dump(trial,stream,ensure_ascii=False,indent=2);stream.write("\n")
    output=data_dir/"task_communication.scn"
    build_preview(scene,aquaflow,output,dynamic=dynamic)
    root=ET.parse(output).getroot()
    moving_robots={robot.get("name"):robot for robot in root.findall("robot")}
    if not dynamic:
        for robot in list(root.findall("robot")):root.remove(robot)
    template=(aquaflow/"scenarios/bricsbot_optical_reference.scn").read_text(encoding="utf-8")
    looks=root.find("looks")
    for record in scene["robots"]:
        name=record["name"];pose=record["pose"]
        text=(template.replace("$(arg vehicle_name)",name)
              .replace("$(arg position)"," ".join(map(str,pose[:3])))
              .replace("$(arg orientation)","0 0 "+str(pose[3]))
              .replace("$(arg led_illuminance)",str(led_illuminance)))
        model=ET.fromstring(text)
        for look in model.findall("looks/look"):
            for old in list(looks):
                if old.get("name")==look.get("name"):looks.remove(old)
            looks.append(copy.deepcopy(look))
        optical=model.find("robot")
        for specs in optical.findall('light/specs'):specs.set('radius',str(float(led_radius)))
        if dynamic:
            # Keep the full tracking model's mass/buoyancy, six thrusters,
            # odometry and ROS control endpoints; replace only optical parts.
            robot=moving_robots[name]
            for node in list(robot):
                if node.tag=="light" or node.tag=="sensor" and node.get("type")=="camera":robot.remove(node)
            for node in optical:
                if node.tag=="light" or node.tag=="sensor" and node.get("type")=="camera":robot.append(copy.deepcopy(node))
        else:
            robot=optical;robot.set("fixed","true");root.append(robot)
        for camera in robot.findall("sensor[@type='camera']"):
            # Exposure starts at 1.0 and only converges 10% per render. Sixty
            # frames can freeze the startup transient above tonemap's clamp.
            # 180 frames reduce that initial bias below 0.02% even at the
            # smallest target exposure in the engine's luminance histogram.
            exposure=ET.SubElement(camera,"ros_exposure",compensation_ev=str(float(exposure_ev)))
            if exposure_lock:exposure.set('lock_after_frames','180')
    ET.ElementTree(root).write(output,encoding="utf-8",xml_declaration=True)
    return catalog["catalog_id"]
