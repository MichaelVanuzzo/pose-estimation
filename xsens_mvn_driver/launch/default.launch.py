from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='xsens_mvn_driver',
            executable='xsens_mvn_driver',
            name='xsens_mvn_driver',
            namespace='xsens/mvn',
            output='screen',
            emulate_tty=True,
            parameters=[
                {'port': 9763},
                {'host_destination': '127.0.0.1'},
                {'frame_id_string': 'world'},
                {'publish_angular_segment_kinematics': True},
                {'publish_center_of_mass': True},
                {'publish_character_metadata': True},
                {'publish_joint_angles': True},
                {'publish_linear_segment_kinematics': True},
                {'publish_tracker_kinematics': True},
                {'publish_virtual_marker_set': True},
                {'topic_angular_segment_kinematics': 'angular_segment_kinematics'},
                {'topic_center_of_mass': 'center_of_mass'},
                {'topic_character_metadata': 'character_metadata'},
                {'topic_joint_angles': 'joint_angles'},
                {'topic_linear_segment_kinematics': 'linear_segment_kinematics'},
                {'topic_tracker_kinematics': 'tracker_kinematics'},
                {'topic_virtual_marker_set': 'virtual_marker_set'}
            ]
        )
    ])
