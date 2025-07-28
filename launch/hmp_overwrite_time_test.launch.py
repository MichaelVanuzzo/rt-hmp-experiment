import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    boxes_cfg = os.path.join(get_package_share_directory("rt_hmp_experiment"), "config", "boxes.yaml")

    horizons = [0.1, 0.2, 0.35, 0.5, 0.75, 1.0]

    for horizon in horizons:
        node = Node(
            package="rt_hmp_experiment",
            executable="rt_hmp_experiment",
            name=f"rt_hmp_experiment_{str(horizon).replace('.', '_')}",
            output="screen",
            parameters=[
                {"use_sim_time": True},
                {"hmp_processing_framerate": 25},
                {"predicted_frames": 25},
                {"prediction_horizon": horizon},
                {"max_dt": 0.35},
                {"input_topic": "/pose_prediction/skeleton_group"},
                {"output_topic": "/experiment"},
                {"marker_id": [22, 23]},
                {"max_std": 1.0},
                {"reset_trigger_time": 10},
                boxes_cfg,
            ],
        )

        ld.add_action(node)

    return ld
