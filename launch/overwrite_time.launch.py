import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    boxes_cfg = os.path.join(get_package_share_directory("rt_hmp_experiment"), "config", "boxes.yaml")

    node = Node(
        package="rt_hmp_experiment",
        executable="rt_experiment",
        name="rt_experiment",
        output="screen",
        parameters=[
            {"use_sim_time": True},
            {"input_topic": "/pose_estimation/xsens2smpl/skeleton"},
            # {"input_topic": "/pose_prediction/skeleton_0"},
            {"output_topic": "/experiment"},
            {"marker_id": [22, 23]},
            {"buffer_max_dt": 1.0},
            {"buffer_min_elements": 0},
            {"max_std": 0.01},
            {"reset_trigger_time": 10},
            boxes_cfg,
        ],
    )

    ld.add_action(node)
    return ld
