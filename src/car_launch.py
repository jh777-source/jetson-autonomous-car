"""실행: ros2 launch car_launch.py"""
import os

from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    nodes = {role: ExecuteProcess(cmd=["python3", os.path.join(HERE, "ros_nodes.py"), role],
                                  output="screen")
             for role in ("motor", "control", "camera", "lane", "stop", "gui")}
    return LaunchDescription(
        # 같은 교실의 다른 로봇과 토픽이 섞이지 않게 이 컴퓨터 안에서만 통신
        [SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1")]
        + list(nodes.values())
        # 화면을 닫으면 모든 노드 종료
        + [RegisterEventHandler(OnProcessExit(target_action=nodes["gui"],
                                              on_exit=[EmitEvent(event=Shutdown())]))])
