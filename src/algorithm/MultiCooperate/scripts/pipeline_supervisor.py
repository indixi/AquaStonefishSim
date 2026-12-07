#!/usr/bin/env python3
"""Retry pre-departure optical tasks while world and controllers keep running."""
import json
import threading
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse, SetBool

from multi_cooperate.experiments.runtime import RuntimeSupervisor
from multi_cooperate.experiments.process import OwnedLaunch


def main():
    rospy.init_node('pipeline_supervisor')
    arguments = rospy.get_param('~launch_arguments')
    # Arguments are strings and passed as argv, never interpreted by a shell.
    command = ['roslaunch', rospy.get_param('~runtime_launch')]
    command += [str(key) + ':=' + str(value) for key, value in sorted(arguments.items())]
    transition_lock = threading.RLock()
    robots = ('leader', 'follower_1', 'follower_2')
    held = []
    leader_state = [None, None]
    leader_subscription = [None]
    leader_generation = [0]

    def observe_leader(message, generation):
        with transition_lock:
            if generation != leader_generation[0]:
                return
            try:
                value = json.loads(message.data)
                leader_state[:] = [value['phase'], time.monotonic()]
            except (ValueError, KeyError, TypeError):
                pass

    def hold(robot, enabled):
        name = '/' + robot + '/executor/communication_hold'
        try:
            rospy.wait_for_service(name, timeout=1.0)
            result = rospy.ServiceProxy(name, SetBool)(enabled)
        except (rospy.ROSException, rospy.ServiceException) as error:
            raise OSError('%s: %s' % (name, error)) from error
        if not result.success:
            raise ValueError('%s: %s' % (robot, result.message))

    def release():
        errors = []
        for robot in list(held):
            try:
                hold(robot, False)
                held.remove(robot)
            except (OSError, ValueError) as error:
                errors.append(str(error))
        if errors:
            raise OSError('; '.join(errors))

    def start():
        # The old session (including latched publishers) is gone before the
        # persistent executors subscribe to the next session's commands.
        release()
        leader_generation[0] += 1
        generation = leader_generation[0]
        if leader_subscription[0] is not None:
            leader_subscription[0].unregister()
        leader_state[:] = [None, None]
        leader_subscription[0] = rospy.Subscriber('/leader/pipeline/state', String,
                                                  lambda msg: observe_leader(msg, generation), queue_size=1)
        return OwnedLaunch(command)

    def stop(process):
        process.stop()

    runtime = RuntimeSupervisor(start, stop)
    state = rospy.Publisher('/multi_cooperate/restart/state', String, queue_size=1, latch=True)

    def restart(_request):
        with transition_lock:
            snapshot = runtime.snapshot()
            if snapshot['restart_pending'] or snapshot['phase'] in ('stopping', 'stop_failed', 'stopped'):
                return TriggerResponse(success=False, message='communication restart is busy or old session has not exited')
            if snapshot['phase'] == 'running':
                phase, stamp = leader_state
                if phase != 'failed' or stamp is None or time.monotonic() - stamp > 2.0:
                    return TriggerResponse(success=False, message='wait for a fresh leader failed state before retrying communication')
            try:
                for robot in robots:
                    if robot not in held:
                        held.append(robot)
                    try:
                        hold(robot, True)
                    except ValueError:
                        held.remove(robot)  # Explicit refusal: no state was changed.
                        raise
                success, message = runtime.request_restart()
                if not success:
                    release()
            except (OSError, ValueError) as error:
                message = str(error)
                try:
                    release()
                except OSError as release_error:
                    message += '; release failed: ' + str(release_error)
                return TriggerResponse(success=False, message=message)
            if success:
                rospy.loginfo('[通信重启] 已接受请求；保留仿真与控制节点，重新下发第1轮任务')
            return TriggerResponse(success=success, message=message)

    service = rospy.Service('/multi_cooperate/restart', Trigger, restart)
    previous = None
    next_publish = 0.0
    try:
        while not rospy.is_shutdown():
            with transition_lock:
                runtime.step()
            current = runtime.snapshot()
            if current != previous:
                if current['phase'] == 'running':
                    rospy.loginfo('[通信会话启动] 第%d次会话已启动；等待驻留与光链路就绪，再下发第1轮任务',
                                  current['run_number'])
                elif current['phase'] in ('failed', 'stop_failed'):
                    rospy.logerr('[实验管理] %s', current['error'])
                elif current['phase'] == 'stopping':
                    rospy.loginfo('[通信重启] 正在清理三台机器人的旧通信和任务会话')
            now = time.monotonic()
            if current != previous or now >= next_publish:
                state.publish(String(data=json.dumps(current, ensure_ascii=False)))
                next_publish = now + 1.0
            previous = current
            time.sleep(0.1)  # Wall time: still works when /clock stops.
    finally:
        service.shutdown()
        with transition_lock:
            runtime.shutdown()
        deadline = time.monotonic() + 12.0
        while not runtime.stopped and time.monotonic() < deadline:
            runtime.step()
            time.sleep(0.1)
        if not runtime.stopped:
            rospy.logerr('[实验管理] 旧通信会话未正常退出；请检查残留通信进程')


if __name__ == '__main__':
    main()
