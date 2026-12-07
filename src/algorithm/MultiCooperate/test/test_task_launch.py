import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
from multi_cooperate.scene.communication import prepare_communication

PACKAGE=Path(__file__).resolve().parents[1]
AQUAFLOW=PACKAGE.parents[1]/"aquaflow_stonefish"

class TaskLaunchTests(unittest.TestCase):
    def test_fixed_water_is_reapplied_without_resampling_cached_trial(self):
        with tempfile.TemporaryDirectory() as d:
            args=(PACKAGE/"config/communication",PACKAGE/"config/mission.yaml",AQUAFLOW,d)
            for dynamic in (False, True):
                prepare_communication(*args,dynamic=dynamic)
                p=Path(d)/"task_communication.scn"
                root=ET.parse(p).getroot()
                self.assertEqual(root.find("environment/ocean/water").get("jerlov"),"0.25")
                preserved={name:(Path(d)/name).read_bytes() for name in
                           ("shared_scene.json","task_catalog.json","trial.json") if (Path(d)/name).exists()}
                root.find("environment/ocean/water").set("jerlov","0.9")
                ET.ElementTree(root).write(p)
                prepare_communication(*args,dynamic=dynamic,trial_seed=999)
                self.assertEqual(ET.parse(p).find("environment/ocean/water").get("jerlov"),"0.25")
                for name,contents in preserved.items():
                    self.assertEqual((Path(d)/name).read_bytes(),contents)

    def test_first_prepare_reuse_and_fixed_optical_hardware(self):
        with tempfile.TemporaryDirectory() as d:
            args=(PACKAGE/"config/mission",PACKAGE/"config/mission.yaml",AQUAFLOW,d)
            prepare_communication(*args,round_id=1)
            p=Path(d);before=(p/"shared_scene.json").read_bytes(),(p/"task_catalog.json").read_bytes()
            prepare_communication(*args,round_id=2)
            self.assertEqual(before,((p/"shared_scene.json").read_bytes(),(p/"task_catalog.json").read_bytes()))
            self.assertFalse((p/"trial.json").exists())
            root=ET.parse(p/"task_communication.scn").getroot()
            robots=root.findall("robot");self.assertEqual(len(robots),3)
            for robot in robots:
                self.assertEqual(robot.get("fixed"),"true")
                self.assertTrue(robot.findall("light"))
                self.assertTrue(robot.findall("sensor[@type='camera']"))
                self.assertNotIn("thrusters",ET.tostring(robot).decode())
            bad=json.loads(before[1]);bad["scene_id"]="wrong"
            (p/"task_catalog.json").write_text(json.dumps(bad))
            with self.assertRaises(ValueError):prepare_communication(*args)
            self.assertEqual(json.loads((p/"task_catalog.json").read_text()),bad)
    def test_optical_configuration_puts_peer_lights_inside_camera(self):
        with tempfile.TemporaryDirectory() as d:
            prepare_communication(PACKAGE/"config/communication",PACKAGE/"config/mission.yaml",AQUAFLOW,d)
            robots={r.get("name"):r for r in ET.parse(Path(d)/"task_communication.scn").getroot().findall("robot")}
            def position(robot,local):
                t=robot.find("world_transform");p=list(map(float,t.get("xyz").split()));yaw=float(t.get("rpy").split()[2])
                c,s=math.cos(yaw),math.sin(yaw)
                return [p[0]+c*local[0]-s*local[1],p[1]+s*local[0]+c*local[1]],yaw
            for observer,peers in [("leader",["follower_1","follower_2"]),("follower_1",["leader"]),("follower_2",["leader"])]:
                camera=robots[observer].find("sensor[@type='camera']")
                origin=list(map(float,camera.find("origin").get("xyz").split()))
                eye,yaw=position(robots[observer],origin)
                limit=math.radians(float(camera.find("specs").get("horizontal_fov"))/2-3)
                for peer in peers:
                    for light in robots[peer].findall("light"):
                        p,_=position(robots[peer],list(map(float,light.find("origin").get("xyz").split())))
                        angle=math.atan2(p[1]-eye[1],p[0]-eye[0])-yaw
                        self.assertLess(abs(math.atan2(math.sin(angle),math.cos(angle))),limit)

    def test_camera_exposure_is_in_scene_and_has_three_rviz_images(self):
        with tempfile.TemporaryDirectory() as d:
            args=(PACKAGE/"config/communication",PACKAGE/"config/mission.yaml",AQUAFLOW,d)
            prepare_communication(*args,exposure_ev=-3.0)
            root=ET.parse(Path(d)/"task_communication.scn").getroot()
            for robot in root.findall("robot"):
                camera=robot.find("sensor[@type='camera']")
                self.assertEqual(float(camera.find("ros_exposure").get("compensation_ev")),-3.0)
            with self.assertRaises(ValueError):prepare_communication(*args,exposure_ev=float("nan"))
        import yaml
        view=yaml.safe_load((PACKAGE/"rviz/task_communication.rviz").read_text())
        images=[v for v in view["Visualization Manager"]["Displays"] if v["Class"]=="rviz/Image"]
        self.assertEqual({v["Image Topic"] for v in images},{"/"+n+"/optical_comm/debug_image" for n in ("leader","follower_1","follower_2")} |
                         {'/multi_cooperate/communication_diagnostics/timeline'})
        self.assertTrue(all(v["Enabled"] for v in images))
        launch=ET.parse(PACKAGE/"launch/task_communication.launch").getroot()
        self.assertIn("task_communication.rviz",launch.find("node[@pkg='rviz']").get("args"))
        for include in launch.findall("include"):
            if "robot_comm.launch" in include.get("file"):
                self.assertEqual(include.find("arg[@name='exposure_compensation_ev']").get("value"),"$(arg camera_exposure_ev)")
                self.assertIsNone(include.find("arg[@name='vision_min_pixels']"))
                self.assertEqual(include.find("arg[@name='profile_file']").get("value"),"$(find optical_comm)/config/hue.yaml")
                self.assertEqual(include.find("arg[@name='frame_format']").get("value"),"whole_task")

    def test_new_launch_has_no_motion_or_truth_nodes(self):
        root=ET.parse(PACKAGE/"launch/task_communication.launch").getroot()
        text=ET.tostring(root).decode()
        for forbidden in ("robot_execution.launch","mission_coordinator.py","target_evaluator.py","robot_executor.py","cascaded_pid"):
            self.assertNotIn(forbidden,text)
        nodes=root.findall(".//node[@type='task_comm_node.py']")
        self.assertEqual(len(nodes),3)
        self.assertEqual([n.get("ns") for n in nodes],["leader","follower_1","follower_2"])
        for n in nodes[1:]:self.assertIsNone(n.find("param[@name='mission_file']"))
        self.assertEqual(len(root.findall(".//include[@file='$(find optical_comm)/launch/robot_comm.launch']")),3)
if __name__=="__main__":unittest.main()
