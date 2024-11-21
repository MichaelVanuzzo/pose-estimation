from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    node = Node(
        package='hiros_skeleton_publisher',
        executable='hiros_skeleton_publisher',
        name='skeleton_publisher',
        namespace='hiros',
        output='screen',
        parameters=[
            {'input_topic': '/input/topic'},
            {'output_topic': '/output/topic'},
            {'criterion': 'min_id'},
            {'id': -1},
            {'frame': '""'},
            {'idx': -1},
            {'ids': [-1,]},
            {'publish_tfs': False},
            {'skeleton_id': -1},
        ]
    )

    ld.add_action(node)
    return ld
