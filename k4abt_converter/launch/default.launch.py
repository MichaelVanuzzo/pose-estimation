import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    joints_cfg = os.path.join(
        get_package_share_directory('hiros_k4abt_converter'),
        'config',
        'joints_config.yaml'
    )

    links_cfg = os.path.join(
        get_package_share_directory('hiros_k4abt_converter'),
        'config',
        'links_config.yaml'
    )

    node = Node(
        package='hiros_k4abt_converter',
        executable='hiros_k4abt_converter',
        name='k4abt_converter',
        namespace='hiros',
        output='screen',
        parameters=[
            {'input_topic': '/input/topic'},
            {'output_topic': '/output/topic'},
            {'publish_tfs': False},
            {'publish_skeleton_group': True},
            {'publish_in_global_reference_frame': False},
            {'global_reference_frame': 'world'},
            {'min_confidence': 0.},
            joints_cfg,
            links_cfg,
        ]
    )

    ld.add_action(node)
    return ld
