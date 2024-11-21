import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    joints_cfg = os.path.join(
        get_package_share_directory('hiros_mvn_converter'),
        'config',
        'joints_config.yaml'
    )

    links_cfg = os.path.join(
        get_package_share_directory('hiros_mvn_converter'),
        'config',
        'links_config.yaml'
    )

    node = Node(
        package='hiros_mvn_converter',
        executable='hiros_mvn_converter',
        name='mvn_converter',
        namespace='hiros',
        output='screen',
        parameters=[
            {'input_linear_segment_kinematics_topic': '/input/topic/segments'},
            {'input_tracker_kinematics_topic': '/input/topic/trackers'},
            {'output_topic': '/output/topic'},
            {'use_linear_segment_kinematics': False},
            {'use_tracker_kinematics': False},
            {'publish_skeleton': False},
            {'publish_tfs': False},
            {'publish_in_global_reference_frame': False},
            {'global_reference_frame': '""'},
            {'override_skeleton_frame': False},
            {'new_frame': '""'},
            {'skeleton_id': -1},
            joints_cfg,
            links_cfg,
        ]
    )

    ld.add_action(node)
    return ld
