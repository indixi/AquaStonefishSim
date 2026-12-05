"""Dynamic optical scene must retain the actual controllable vehicle model."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from multi_cooperate.scene.communication import prepare_communication

PACKAGE=Path(__file__).resolve().parents[1]
AQUAFLOW=PACKAGE.parents[1]/"aquaflow_stonefish"

class PipelineSceneTests(unittest.TestCase):
    def prepare(self,path,**kwargs):
        return prepare_communication(PACKAGE/"config/communication",PACKAGE/"config/mission.yaml",AQUAFLOW,path,**kwargs)

    def test_dynamic_optics_keep_thrusters_mass_and_local_odometry(self):
        with tempfile.TemporaryDirectory() as directory:
            self.prepare(directory,dynamic=True,led_illuminance=321.,exposure_ev=-3.)
            root=ET.parse(Path(directory)/"task_communication.scn").getroot()
            robots=root.findall("robot");self.assertEqual(len(robots),3)
            for robot in robots:
                name=robot.get("name")
                self.assertEqual(robot.get("fixed"),"false")
                self.assertEqual(len(robot.findall("actuator[@type='thruster']")),6)
                self.assertEqual(len(robot.findall("base_link/internal_part")),2)
                self.assertEqual(robot.find("sensor[@type='odometry']/ros_publisher").get("topic"),"/"+name+"/odometry")
                self.assertEqual(robot.find("ros_subscriber").get("thrusters"),"/"+name+"/setpoint/pwm")
                self.assertIsNotNone(robot.find("ros_base_link_transforms"))
                lights=robot.findall("light");self.assertEqual(len(lights),8)
                self.assertEqual(len({light.get("name") for light in lights}),8)
                self.assertTrue(all(float(light.find("specs").get("illuminance"))==321. for light in lights))
                cameras=robot.findall("sensor[@type='camera']");self.assertEqual(len(cameras),1)
                self.assertEqual(float(cameras[0].get("rate")),30.)
                self.assertEqual(cameras[0].find("ros_publisher").get("topic"),"/"+name+"/rgb")
                self.assertEqual(float(cameras[0].find("ros_exposure").get("compensation_ev")),-3.)
                self.assertEqual(robot.findall("sensor[@type='depthcamera']"),[])

    def test_trial_scene_and_catalog_are_reused_without_overwriting_experiment(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory);self.prepare(path,dynamic=True,trial_seed=17,trial_id="first")
            filenames=("shared_scene.json","task_catalog.json","trial.json")
            before={name:(path/name).read_bytes() for name in filenames}
            self.prepare(path,dynamic=True,trial_seed=99,trial_id="second")
            self.assertEqual(before,{name:(path/name).read_bytes() for name in filenames})
            trial=json.loads(before["trial.json"]);scene=json.loads(before["shared_scene.json"])
            self.assertEqual(trial["scene_id"],scene["scene_id"])
            self.assertEqual(trial["seed"],17);self.assertEqual(trial["trial_id"],"first")
            self.assertIn(trial["target_region_id"],{region["id"] for region in scene["regions"]})

    def test_invalid_existing_trial_is_not_replaced(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory);self.prepare(path,dynamic=True)
            trial=json.loads((path/"trial.json").read_text())
            for change in ({"scene_id":"wrong"},{"target_region_id":False},{"target_region_id":999}):
                bad=dict(trial,**change);data=json.dumps(bad)
                (path/"trial.json").write_text(data)
                with self.assertRaises(ValueError):self.prepare(path,dynamic=True)
                self.assertEqual((path/"trial.json").read_text(),data)

    def test_static_mode_does_not_create_trial_or_motion_hardware(self):
        with tempfile.TemporaryDirectory() as directory:
            self.prepare(directory)
            path=Path(directory);self.assertFalse((path/"trial.json").exists())
            for robot in ET.parse(path/"task_communication.scn").getroot().findall("robot"):
                self.assertEqual(robot.get("fixed"),"true")
                self.assertEqual(robot.findall("actuator"),[])

    def test_cli_dynamic_flags_prepare_reusable_scene_and_trial(self):
        with tempfile.TemporaryDirectory() as directory:
            command=[sys.executable,"-B",str(PACKAGE/"scripts/prepare_task_communication.py"),
                     "--config",str(PACKAGE/"config/communication"),"--mission",str(PACKAGE/"config/mission.yaml"),
                     "--aquaflow",str(AQUAFLOW),"--output",directory,"--dynamic","--trial-seed","321","--trial-id","cli"]
            result=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            path=Path(directory);trial=json.loads((path/"trial.json").read_text())
            self.assertEqual(trial["seed"],321);self.assertEqual(trial["trial_id"],"cli")
            catalog=json.loads((path/"task_catalog.json").read_text())
            self.assertEqual(result.stdout.strip(),catalog["catalog_id"])
            again=subprocess.run(command,capture_output=True,text=True)
            self.assertEqual(again.returncode,0,again.stderr)
            self.assertEqual(again.stdout,result.stdout)

if __name__=="__main__":unittest.main()
