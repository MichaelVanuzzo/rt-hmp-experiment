import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    ld = LaunchDescription()

    declare_use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (bag) clock if true",
    )
    ld.add_action(declare_use_sim_time_arg)
    use_sim_time = LaunchConfiguration("use_sim_time")

    declare_output_topic_arg = DeclareLaunchArgument(
        "output_topic",
        default_value="/experiment",
        description="Output MarkerArray topic for boxes and tracked keypoints",
    )
    ld.add_action(declare_output_topic_arg)
    output_topic = LaunchConfiguration("output_topic")

    declare_trigger_topic_arg = DeclareLaunchArgument(
        "trigger_topic",
        default_value="/trigger_task",
        description="Output topic for triggered robot task commands",
    )
    ld.add_action(declare_trigger_topic_arg)
    trigger_topic = LaunchConfiguration("trigger_topic")

    boxes_cfg = os.path.join(get_package_share_directory("rt_hmp_experiment"), "config", "boxes.yaml")

    node = Node(
        package="rt_hmp_experiment",
        executable="rt_experiment",
        name="rt_experiment",
        output="screen",
        parameters=[
            {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            {"input_topic": "/pose_estimation/xsens2smpl/skeleton"},
            {"output_topic": output_topic},
            {"trigger_topic": trigger_topic},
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
