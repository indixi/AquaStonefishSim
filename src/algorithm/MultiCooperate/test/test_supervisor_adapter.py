"""Exercise the service, launch argv and cleanup with ROS/process test doubles."""
import ast
import json
from pathlib import Path
import signal
from types import SimpleNamespace as NS
import unittest

from multi_cooperate.experiments.runtime import RuntimeSupervisor


class SupervisorAdapterTests(unittest.TestCase):
    def test_service_relaunches_same_arguments_and_shutdown_cleans_up(self):
        source=Path(__file__).resolve().parents[1]/'scripts/pipeline_supervisor.py'
        tree=ast.parse(source.read_text(encoding='utf-8'))
        main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        clock=[0.0];iterations=[0];calls=[];processes=[];signals=[];states=[];replies=[];services={}
        args={'data_dir':'/tmp/a scene with spaces','start_simulator':' 1 ','trial_id':'01'}
        def popen(command, **kwargs):
            self.assertTrue(all(p.returncode is not None for p in processes))
            calls.append((command,kwargs))
            process=NS(pid=100+len(processes),returncode=None)
            process.poll=lambda:process.returncode
            process.stop=lambda:killpg(process.pid,signal.SIGINT)
            processes.append(process)
            return process
        def killpg(pid, sig):
            signals.append((pid,sig))
            next(p for p in processes if p.pid==pid).returncode=0
        def service(name, kind, callback):
            services[name]=callback
            return NS(shutdown=lambda:services.clear())
        def is_shutdown():
            iterations[0]+=1
            if iterations[0]==2:
                callback=services['/multi_cooperate/restart']
                replies.extend([callback(None),callback(None)])
            return iterations[0]>=5
        def sleep(seconds):clock[0]+=seconds
        rospy=NS(init_node=lambda name:None,
                 get_param=lambda name:{'~launch_arguments':args,'~runtime_launch':'/pkg/pipeline_runtime.launch'}[name],
                 Publisher=lambda *a,**k:NS(publish=lambda msg:states.append(json.loads(msg.data))),
                 Service=service,is_shutdown=is_shutdown,loginfo=lambda *a:None,logerr=lambda *a:None)
        env={'rospy':rospy,'String':NS,'Trigger':object,'TriggerResponse':NS,
             'RuntimeSupervisor':RuntimeSupervisor,'json':json,'signal':signal,
             'OwnedLaunch':popen,
             'time':NS(monotonic=lambda:clock[0],sleep=sleep)}
        exec(compile(ast.Module(body=[main],type_ignores=[]),str(source),'exec'),env)
        env['main']()
        self.assertEqual(len(calls),2)
        self.assertEqual(calls[0],calls[1])
        self.assertEqual(calls[0][0],['roslaunch','/pkg/pipeline_runtime.launch',
                                     'data_dir:=/tmp/a scene with spaces','start_simulator:= 1 ','trial_id:=01'])
        self.assertEqual(calls[0][1],{})
        self.assertEqual([r.success for r in replies],[True,False])
        self.assertEqual(signals,[(100,signal.SIGINT),(101,signal.SIGINT)])
        self.assertEqual(services,{})
        self.assertEqual(states[-1]['run_number'],2)


if __name__=='__main__':unittest.main()
