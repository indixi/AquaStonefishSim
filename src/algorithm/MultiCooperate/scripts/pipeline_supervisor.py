#!/usr/bin/env python3
"""Restart the complete simulated experiment without resetting the ROS master."""
import json
import time

import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from multi_cooperate.experiments.runtime import RuntimeSupervisor
from multi_cooperate.experiments.process import OwnedLaunch


def main():
    rospy.init_node('pipeline_supervisor')
    arguments = rospy.get_param('~launch_arguments')
    # Arguments are strings and passed as argv, never interpreted by a shell.
    command = ['roslaunch', rospy.get_param('~runtime_launch')]
    command += [str(key) + ':=' + str(value) for key, value in sorted(arguments.items())]

    def start():
        return OwnedLaunch(command)

    def stop(process):
        process.stop()

    runtime = RuntimeSupervisor(start, stop,
                                restart_allowed=str(arguments['start_simulator']).strip().lower() in ('true', '1'))
    state = rospy.Publisher('/multi_cooperate/restart/state', String, queue_size=1, latch=True)

    def restart(_request):
        success, message = runtime.request_restart()
        if success:
            rospy.loginfo('[重新开始任务] 已接受请求；关闭旧运行后，从第1轮重新开始')
        return TriggerResponse(success=success, message=message)

    service = rospy.Service('/multi_cooperate/restart', Trigger, restart)
    previous = None
    next_publish = 0.0
    try:
        while not rospy.is_shutdown():
            runtime.step()
            current = runtime.snapshot()
            if current != previous:
                if current['phase'] == 'running':
                    rospy.loginfo('[实验启动] 第%d次运行已启动；等待场景和节点就绪，再下发第1轮任务',
                                  current['run_number'])
                elif current['phase'] in ('failed', 'stop_failed'):
                    rospy.logerr('[实验管理] %s', current['error'])
                elif current['phase'] == 'stopping':
                    rospy.loginfo('[实验重启] 正在关闭旧仿真及任务节点')
            now = time.monotonic()
            if current != previous or now >= next_publish:
                state.publish(String(data=json.dumps(current, ensure_ascii=False)))
                next_publish = now + 1.0
            previous = current
            time.sleep(0.1)  # Wall time: still works when /clock stops.
    finally:
        service.shutdown()
        runtime.shutdown()
        deadline = time.monotonic() + 12.0
        while not runtime.stopped and time.monotonic() < deadline:
            runtime.step()
            time.sleep(0.1)
        if not runtime.stopped:
            rospy.logerr('[实验管理] 旧运行未正常退出；请检查残留 roslaunch/仿真进程')


if __name__ == '__main__':
    main()
