"""ROS launch contracts for the optical search pipeline (no ROS runtime)."""
import ast
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml

PACKAGE=Path(__file__).resolve().parents[1]
OPTICAL=PACKAGE.parent/"optical_comm"
NAMES=("leader","follower_1","follower_2")

def arguments(element):
    return {child.get("name"):child.get("value") for child in element.findall("arg")}

class PipelineLaunchTests(unittest.TestCase):
    def setUp(self):
        self.root=ET.parse(PACKAGE/"launch/pipeline_runtime.launch").getroot()
        self.robot=ET.parse(PACKAGE/"launch/pipeline_robot.launch").getroot()
        self.world=ET.parse(PACKAGE/"launch/pipeline.launch").getroot()

    def test_public_entry_owns_runtime_and_forwards_all_arguments_as_strings(self):
        wrapper=ET.parse(PACKAGE/"launch/pipeline.launch").getroot()
        self.assertEqual(len(wrapper.findall("include")),5)
        self.assertIsNotNone(wrapper.find("include[@file='$(find multi_cooperate)/launch/communication_diagnostics.launch']"))
        self.assertEqual(len(wrapper.findall("node")),4)
        supervisor=wrapper.find("node[@type='pipeline_supervisor.py']")
        self.assertIsNotNone(supervisor)
        self.assertEqual(supervisor.get("required"),"true")
        self.assertEqual(supervisor.get("clear_params"),"true")
        self.assertEqual(supervisor.find("param[@name='runtime_launch']").get("value"),
                         "$(find multi_cooperate)/launch/pipeline_runtime.launch")
        runtime_args={a.get('name'):a.get('default') for a in self.root.findall('arg') if a.get('default') is not None}
        self.assertEqual({a.get('name'):a.get('default') for a in wrapper.findall('arg') if a.get('default') is not None},runtime_args)
        forwarded={p.get('name').split('/',1)[1]:p for p in supervisor.findall('param')
                   if p.get('name').startswith('launch_arguments/')}
        self.assertEqual(set(forwarded),set(runtime_args))
        for name,param in forwarded.items():
            expected='allocated_mission' if name=='mission_file' else name
            self.assertEqual(param.get('value'),'$(arg '+expected+')')
            self.assertEqual(param.get('type'),'str')
        self.assertIn('scripts/pipeline_supervisor.py',(PACKAGE/'CMakeLists.txt').read_text())

    def test_restart_child_cannot_recreate_world_or_controllers(self):
        self.assertEqual(self.root.findall('node'),[])
        self.assertEqual(self.root.findall("param[@command]"),[])
        for include in self.root.findall('include'):
            self.assertEqual(include.get('file'),'$(find multi_cooperate)/launch/pipeline_robot.launch')
            self.assertEqual(arguments(include)['start_execution'],'false')
        execution=self.robot.find("include[@file='$(find multi_cooperate)/launch/robot_execution.launch']")
        self.assertEqual(execution.get('if'),'$(arg start_execution)')
        owners=self.world.findall("include[@file='$(find multi_cooperate)/launch/robot_execution.launch']")
        self.assertEqual({arguments(i)['robot'] for i in owners},set(NAMES))

    def test_three_local_pipeline_nodes_replace_the_old_coordinators(self):
        includes=self.root.findall("include[@file='$(find multi_cooperate)/launch/pipeline_robot.launch']")
        self.assertEqual(len(includes),3)
        self.assertEqual([(arguments(i)["robot"],arguments(i)["node_id"],arguments(i)["role"]) for i in includes],
                         [("leader","1","leader"),("follower_1","2","follower"),("follower_2","3","follower")])
        nodes=self.robot.findall("node")
        self.assertEqual([node.get("type") for node in nodes],["pipeline_node.py"])
        self.assertEqual(nodes[0].get("ns"),"$(arg robot)")
        self.assertEqual(nodes[0].find("param[@name='mission_file']").get("if"),"$(eval arg('role') == 'leader')")
        text=ET.tostring(self.root).decode()+ET.tostring(self.robot).decode()
        for forbidden in ("mission_coordinator.py","task_comm_node.py","task_communication.launch","mission.launch"):
            self.assertNotIn(forbidden,text)
        self.assertEqual(self.root.find("param[@name='use_sim_time']").get("value"),"false")

    def test_controlled_optics_and_holding_executor_use_local_namespace(self):
        optical=self.robot.find("include[@file='$(find optical_comm)/launch/robot_comm.launch']")
        opts=arguments(optical)
        self.assertEqual(opts["vehicle_name"],"$(arg robot)")
        self.assertEqual(opts['result_catalog'],'$(arg catalog_file)')
        self.assertEqual(opts["frame_format"],"whole_task")

    def test_scene_helper_and_short_ack_are_explicit_and_old_entry_stays_default(self):
        self.assertEqual(self.root.find("arg[@name='scene_auxiliary']").get('default'),'true')
        for include in self.root.findall("include[@file='$(find multi_cooperate)/launch/pipeline_robot.launch']"):
            self.assertEqual(arguments(include)['scene_auxiliary'],'$(arg scene_auxiliary)')
        optical=self.robot.find("include[@file='$(find optical_comm)/launch/robot_comm.launch']")
        opts=arguments(optical)
        self.assertEqual(opts['ack_without_preamble'],'$(arg scene_auxiliary)')
        self.assertEqual(opts['auxiliary_config'],'$(arg auxiliary_config)')
        default=ET.parse(OPTICAL/'launch/robot_comm.launch').getroot()
        self.assertEqual(default.find("arg[@name='ack_without_preamble']").get('default'),'false')
        self.assertEqual(default.find("arg[@name='scene_auxiliary']").get('default'),'false')
        cfg=yaml.safe_load((PACKAGE/'config/communication/scenario_helpers.yaml').read_text(encoding='utf-8'))
        self.assertEqual(cfg['signals']['stable_frames'],3)
        self.assertEqual(cfg['presence']['dual_min_fraction'],.3)
        self.assertEqual(opts["controlled_receiver"],"true")
        optical_node=ET.parse(OPTICAL/"launch/robot_comm.launch").getroot().find("node")
        self.assertIsNone(optical_node.find("param[@name='hue_vision/min_pixels']"))
        self.assertNotIn('vision_min_pixels',ET.tostring(self.root).decode()+ET.tostring(self.robot).decode())
        self.assertEqual(opts['profile_file'],'$(find optical_comm)/config/hue.yaml')
        self.assertEqual(optical_node.get("ns"),"$(arg vehicle_name)")
        self.assertEqual(optical_node.find("param[@name='controlled_receiver']").get("value"),"$(arg controlled_receiver)")
        self.assertEqual(optical_node.find("param[@name='frame_format']").get("value"),"$(arg frame_format)")
        executor=self.robot.find("include[@file='$(find multi_cooperate)/launch/robot_execution.launch']")
        opts=arguments(executor)
        self.assertEqual(opts["hold_before_task"],"true")
        self.assertEqual(opts["stop_topic"],"/$(arg robot)/mission/stop")
        execution=ET.parse(PACKAGE/"launch/robot_execution.launch").getroot()
        group=execution.find("group");self.assertEqual(group.get("ns"),"$(arg robot)")
        node=group.find("node[@type='robot_executor.py']")
        self.assertEqual(node.find("param[@name='hold_before_task']").get("value"),"$(arg hold_before_task)")
        self.assertEqual(node.find("param[@name='stop_topic']").get("value"),"$(arg stop_topic)")

    def test_truth_file_is_separate_from_robot_nodes_and_allocation_is_leader_only(self):
        consumers=[node.get("type") for node in self.world.findall("node") if node.find("param[@name='trial_file']") is not None]
        self.assertEqual(set(consumers),{"target_evaluator.py","visualization_node.py"})
        self.assertEqual(self.robot.findall(".//param[@name='trial_file']"),[])
        source=(PACKAGE/"scripts/pipeline_node.py").read_text(encoding="utf-8-sig")
        tree=ast.parse(source)
        parameter_calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)
                         and n.func.attr=="get_param" and n.args and isinstance(n.args[0],ast.Constant)]
        self.assertNotIn("~trial_file",[n.args[0].value for n in parameter_calls])
        guards=[n for n in ast.walk(tree) if isinstance(n,ast.If) and ast.unparse(n.test)=="self.identity == 1"]
        self.assertTrue(any("~mission_file" in ast.unparse(n) for n in guards))
        # Peer odometry may approximate docking perception, but only own local
        # mission status may supply found/arrived state to the application.
        subscriptions=[n.args[0].value for n in ast.walk(tree) if isinstance(n,ast.Call)
                       and isinstance(n.func,ast.Attribute) and n.func.attr=="Subscriber"
                       and n.args and isinstance(n.args[0],ast.Constant)]
        self.assertIn("mission/status",subscriptions)
        self.assertFalse(any(topic.startswith("/") and "/mission/" in topic for topic in subscriptions))

    def test_dynamic_preparation_and_simulator_share_the_generated_scenario(self):
        command=self.world.find("param[@name='/multi_cooperate/prepared_pipeline_catalog']").get("command")
        self.assertIn("prepare_allocation.py --dynamic",command)
        self.assertIn('config/allocation.yaml',command)
        self.assertIn('config/search_task.yaml',command)
        self.assertIn('--experiment "$(arg experiment_file)"',command)
        self.assertEqual(self.world.find("arg[@name='allocated_mission']").get('value'),
                         '$(arg data_dir)/leader_mission.yaml')
        for flag in ("--trial-seed","--trial-id","--exposure-ev","--led-illuminance"):
            self.assertIn(flag,command)
        self.assertIn('--output "$(arg data_dir)"',command)
        simulator=self.world.find("include[@file='$(find stonefish_ros)/launch/simulator.launch']")
        self.assertEqual(arguments(simulator)["scenario_description"],"$(arg data_dir)/task_communication.scn")
        self.assertEqual(self.root.find("arg[@name='scene_file']").get("value"),"$(arg data_dir)/shared_scene.json")
        self.assertEqual(self.root.find("arg[@name='catalog_file']").get("value"),"$(arg data_dir)/task_catalog.json")
        self.assertEqual(self.root.find("arg[@name='data_dir']").get("default"),"$(env HOME)/.ros/multi_cooperate/pipeline_near_bright_v2")
        for node in self.world.findall("node"):
            trial=node.find("param[@name='trial_file']")
            if trial is not None:self.assertEqual(trial.get("value"),"$(arg data_dir)/trial.json")

    def test_rviz_and_installation_expose_all_three_local_results(self):
        rviz=self.world.find("node[@pkg='rviz']")
        self.assertIn("/rviz/pipeline.rviz",rviz.get("args"))
        displays=yaml.safe_load((PACKAGE/"rviz/pipeline.rviz").read_text())["Visualization Manager"]["Displays"]
        images=[d for d in displays if d["Class"]=="rviz/Image"]
        paths=[d for d in displays if d["Class"]=="rviz/Path"]
        self.assertEqual({d["Image Topic"] for d in images},{"/"+n+"/optical_comm/debug_image" for n in NAMES} |
                         {'/multi_cooperate/communication_diagnostics/timeline'})
        self.assertEqual({d["Topic"] for d in paths},{"/"+n+"/planning/actual" for n in NAMES})
        self.assertTrue(all(d["Enabled"] for d in images+paths))
        cmake=(PACKAGE/"CMakeLists.txt").read_text()
        installation=cmake.split("catkin_install_python(PROGRAMS",1)[1].split("DESTINATION",1)[0]
        self.assertIn("scripts/pipeline_node.py",installation)
        self.assertIn("scripts/prepare_task_communication.py",installation)

if __name__=="__main__":unittest.main()
