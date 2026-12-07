"""ROS adapter tests for communication-only restart and executor preparation."""
import ast
import json
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import unittest
from multi_cooperate.experiments.runtime import RuntimeSupervisor

class SupervisorAdapterTests(unittest.TestCase):
    def exercise(self, leader_phase='failed', refused=None, lost_response=False):
        source=Path(__file__).resolve().parents[1]/'scripts/pipeline_supervisor.py'
        tree=ast.parse(source.read_text(encoding='utf-8'))
        main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        clock=[0.];iterations=[0];calls=[];processes=[];events=[];states=[];replies=[];services={};held=set();observations=[]
        args={'data_dir':'/tmp/a scene with spaces','start_simulator':'false','trial_id':'01'}
        def launch(command):
            self.assertFalse(held)
            self.assertTrue(all(p.returncode is not None for p in processes))
            calls.append(command);events.append('launch')
            process=NS(pid=len(processes),returncode=None)
            process.poll=lambda:process.returncode
            def stop():
                events.append('stop');process.returncode=0
            process.stop=stop;processes.append(process)
            return process
        def service(name,kind,callback):
            services[name]=callback
            return NS(shutdown=lambda:services.clear())
        def proxy(name,kind):
            robot=name.split('/')[1]
            def call(value):
                events.append(('hold:' if value else 'release:')+robot)
                if value and robot==refused:return NS(success=False,message='already exploring')
                if value:held.add(robot)
                else:held.discard(robot)
                if value and lost_response and robot=='follower_1':raise OSError('lost hold response')
                return NS(success=True,message='ok')
            return call
        def subscribe(name,kind,callback,**kwargs):
            self.assertEqual(name,'/leader/pipeline/state')
            observations.append(callback)
            return NS(unregister=lambda:None)
        def is_shutdown():
            iterations[0]+=1
            if iterations[0]==2:
                observations[-1](NS(data=json.dumps({'phase':leader_phase})))
                callback=services['/multi_cooperate/restart']
                replies.extend([callback(None),callback(None)])
            if iterations[0]==4 and refused is None and not lost_response and leader_phase=='failed':
                observations[0](NS(data=json.dumps({'phase':'failed'})))  # A queued old callback.
                replies.append(services['/multi_cooperate/restart'](None))
            return iterations[0]>=5
        def sleep(seconds):clock[0]+=seconds
        ros=NS(init_node=lambda name:None,
               get_param=lambda name:{'~launch_arguments':args,'~runtime_launch':'/pkg/pipeline_runtime.launch'}[name],
               Publisher=lambda *a,**k:NS(publish=lambda msg:states.append(json.loads(msg.data))),
               Subscriber=subscribe,Service=service,ServiceProxy=proxy,wait_for_service=lambda *a,**k:None,
               is_shutdown=is_shutdown,loginfo=lambda *a:None,logerr=lambda *a:None,
               ROSException=OSError,ServiceException=OSError)
        env={'rospy':ros,'String':NS,'Trigger':object,'TriggerResponse':NS,'SetBool':object,
             'RuntimeSupervisor':RuntimeSupervisor,'json':json,'threading':threading,
             'OwnedLaunch':launch,'time':NS(monotonic=lambda:clock[0],sleep=sleep)}
        exec(compile(ast.Module(body=[main],type_ignores=[]),str(source),'exec'),env)
        env['main']()
        self.assertFalse(held)
        self.assertFalse(services)
        return calls,events,replies

    def test_only_session_relaunches_after_all_idle_executors_are_prepared(self):
        calls,events,replies=self.exercise()
        self.assertEqual(len(calls),2);self.assertEqual(calls[0],calls[1])
        self.assertIn('data_dir:=/tmp/a scene with spaces',calls[0])
        self.assertIn('start_simulator:=false',calls[0])  # External simulator is also preserved.
        self.assertEqual([r.success for r in replies],[True,False,False])
        self.assertEqual(events,['launch','hold:leader','hold:follower_1','hold:follower_2','stop',
                                 'release:leader','release:follower_1','release:follower_2','launch','stop'])

    def test_exploring_leader_cannot_restart(self):
        calls,events,replies=self.exercise(leader_phase='exploring')
        self.assertEqual(len(calls),1)
        self.assertEqual(events,['launch','stop'])
        self.assertTrue(all(not r.success for r in replies))

    def test_executor_refusal_rolls_back_preparation_without_stopping_session(self):
        calls,events,replies=self.exercise(refused='follower_2')
        self.assertEqual(len(calls),1)
        self.assertTrue(all(not r.success for r in replies))
        self.assertEqual(events.count('stop'),1)  # Only outer shutdown.
        self.assertIn('release:leader',events)
        self.assertIn('release:follower_1',events)

    def test_lost_hold_response_still_releases_that_executor(self):
        calls,events,replies=self.exercise(lost_response=True)
        self.assertEqual(len(calls),1)
        self.assertTrue(all(not r.success for r in replies))
        self.assertIn('release:follower_1',events)

    def nested(self,name,env):
        tree=ast.parse((Path(__file__).resolve().parents[1]/'scripts/pipeline_supervisor.py').read_text(encoding='utf-8'))
        main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        function=next(n for n in main.body if isinstance(n,ast.FunctionDef) and n.name==name)
        exec(compile(ast.Module(body=[function],type_ignores=[]),'supervisor','exec'),env)
        return env[name]

    def test_release_attempts_all_robots_when_first_one_fails(self):
        held=['leader','follower_1','follower_2'];attempts=[]
        def hold(robot,enabled):
            attempts.append(robot)
            if robot=='leader':raise OSError('unreachable')
        release=self.nested('release',{'held':held,'hold':hold})
        with self.assertRaises(OSError):release()
        self.assertEqual(attempts,['leader','follower_1','follower_2'])
        self.assertEqual(held,['leader'])

    def test_old_callback_cannot_overwrite_state_during_session_switch(self):
        entered=threading.Event();resume=threading.Event();switching=threading.Event();switched=threading.Event()
        lock=threading.RLock();generation=[1];state=[None,None]
        def decode(_):
            entered.set();resume.wait(2)
            return {'phase':'failed'}
        callback=self.nested('observe_leader',{'transition_lock':lock,'leader_generation':generation,
                              'leader_state':state,'json':NS(loads=decode),'time':NS(monotonic=lambda:1)})
        def switch():
            switching.set()
            with lock:generation[0]=2;state[:]=[None,None]
            switched.set()
        old=threading.Thread(target=callback,args=(NS(data='old'),1));old.start()
        self.assertTrue(entered.wait(1))
        new=threading.Thread(target=switch);new.start();self.assertTrue(switching.wait(1))
        switched.wait(.05);resume.set();old.join(2);new.join(2)
        self.assertEqual(state,[None,None])

if __name__=='__main__':unittest.main()
