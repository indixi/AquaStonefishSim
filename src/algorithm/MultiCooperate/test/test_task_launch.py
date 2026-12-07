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
            prepare_communication(*args,exposure_ev=-3.0,exposure_lock=True)
            root=ET.parse(Path(d)/"task_communication.scn").getroot()
            for robot in root.findall("robot"):
                camera=robot.find("sensor[@type='camera']")
                self.assertEqual(float(camera.find("ros_exposure").get("compensation_ev")),-3.0)
                warmup=int(camera.find('ros_exposure').get('lock_after_frames'))
                # Engine exposure starts at 1 and adapts by 0.1 per rendered
                # image. Check the startup bias at the darkest exposure target
                # represented by its [-1, 11] log-luminance histogram, rather
                # than freezing the initial transient behind tonemap's clamp.
                target=1.0/(1.2*8.0*2.0**11)
                exposure=1.0
                for _ in range(warmup+1):  # includes initial EV-setting frame
                    exposure+=(target-exposure)*0.1
                self.assertLess(abs(exposure-target)/target,0.01,
                                'exposure locked before startup bias settled')
            with self.assertRaises(ValueError):prepare_communication(*args,exposure_ev=float("nan"))
        import yaml
        view=yaml.safe_load((PACKAGE/"rviz/task_communication.rviz").read_text())
        images=[v for v in view["Visualization Manager"]["Displays"] if v["Class"]=="rviz/Image"]
        self.assertEqual({v["Image Topic"] for v in images},{"/"+n+"/optical_comm/debug_image" for n in ("leader","follower_1","follower_2")})
        self.assertTrue(all(v["Enabled"] for v in images))
        launch=ET.parse(PACKAGE/"launch/task_communication.launch").getroot()
        self.assertIn("task_communication.rviz",launch.find("node[@pkg='rviz']").get("args"))
        for include in launch.findall("include"):
            if "robot_comm.launch" in include.get("file"):
                self.assertEqual(include.find("arg[@name='exposure_compensation_ev']").get("value"),"$(arg camera_exposure_ev)")
                self.assertEqual(include.find("arg[@name='vision_min_pixels']").get("value"),"$(arg vision_min_pixels)")
                self.assertEqual(include.find("arg[@name='frame_format']").get("value"),"whole_task")
                self.assertEqual(include.find("arg[@name='require_exposure_lock']").get("value"),'$(arg camera_exposure_lock)')

    def test_exposure_comparison_rebuilds_scene_without_changing_catalog(self):
        for dynamic in (False,True):
            with self.subTest(dynamic=dynamic),tempfile.TemporaryDirectory() as d:
                args=(PACKAGE/'config/communication',PACKAGE/'config/mission.yaml',AQUAFLOW,d)
                prepare_communication(*args,dynamic=dynamic,exposure_lock=True)
                scene=(Path(d)/'shared_scene.json').read_bytes()
                catalog=(Path(d)/'task_catalog.json').read_bytes()
                prepare_communication(*args,dynamic=dynamic,led_radius=.012)
                root=ET.parse(Path(d)/'task_communication.scn').getroot()
                cameras=root.findall("robot/sensor[@type='camera']/ros_exposure")
                self.assertEqual(len(cameras),3)
                self.assertTrue(all(c.get('lock_after_frames') is None for c in cameras))
                self.assertTrue(all(float(c.get('compensation_ev'))==-2 for c in cameras))
                lights=root.findall('robot/light/specs')
                self.assertEqual(len(lights),24)
                self.assertTrue(all(float(l.get('radius'))==.012 for l in lights))
                self.assertEqual((Path(d)/'shared_scene.json').read_bytes(),scene)
                self.assertEqual((Path(d)/'task_catalog.json').read_bytes(),catalog)
                prepare_communication(*args,dynamic=dynamic,exposure_lock=True)
                root=ET.parse(Path(d)/'task_communication.scn').getroot()
                self.assertTrue(all(c.get('lock_after_frames')=='180' for c in root.findall("robot/sensor[@type='camera']/ros_exposure")))
                self.assertTrue(all(float(l.get('radius'))==.018 for l in root.findall('robot/light/specs')))

    def test_both_entry_points_wire_exposure_and_radius_to_generation(self):
        for name in ('pipeline.launch','task_communication.launch'):
            root=ET.parse(PACKAGE/'launch'/name).getroot()
            self.assertEqual(root.find("arg[@name='camera_exposure_lock']").get('default'),'false')
            self.assertEqual(root.find("arg[@name='led_radius']").get('default'),'0.018')
            command=next(p.get('command') for p in root.findall('param') if p.get('command'))
            self.assertIn('--exposure-lock "$(arg camera_exposure_lock)"',command)
            self.assertIn('--led-radius "$(arg led_radius)"',command)
            for inc in root.findall('include'):
                if 'pipeline_robot.launch' in inc.get('file'):
                    self.assertEqual(inc.find("arg[@name='camera_exposure_lock']").get('value'),'$(arg camera_exposure_lock)')
        robot=ET.parse(PACKAGE/'launch/pipeline_robot.launch').getroot()
        opt=robot.find("include[@file='$(find optical_comm)/launch/robot_comm.launch']")
        self.assertEqual(opt.find("arg[@name='require_exposure_lock']").get('value'),'$(arg camera_exposure_lock)')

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
