# Hi-ROS Xsens MVN Converter

Convert linear and angular segment kinematics estimated by the `xsens_mvn_driver` into [StampedSkeleton](https://github.com/hiros-unipd/skeleton_msgs) messages.

## Dependencies
* `xsens_mvn_driver`
* [Hi-ROS Skeleton Messages](https://github.com/hiros-unipd/skeleton_msgs)

## Parameters
| Parameter | Description |
| --- | --- |
| `angular_segment_kinematics_topic` | Input `AngularSegmentKinematics` topic published by `xsens_mvn_driver` |
| `linear_segment_kinematics_topic` | Input `LinearSegmentKinematics` topic published by `xsens_mvn_driver` |
| `output_topic` | Output `StampedSkeleton` topic |
| `publish_skeleton` | Set if body poses should be published as `StampedSkeleton` messages |
| `publish_tfs` | Set if body poses should be published as ROS TFs |
| `publish_in_global_reference_frame` | Set if body poses should be published with respect to a global reference frame |
| `global_reference_frame` | Global reference frame name |
| `override_skeleton_frame` | Override the outgoing skeleton frame ID with `new_frame` |
| `new_frame` | Replacement frame ID used when `override_skeleton_frame` is `true` |
| `skeleton_id` | ID to assign to the published `StampedSkeleton` |
| `config/joints_config` | Joints configuration: name and ID |
| `config/links_config` | Links configuration: ID, name, parent_joint_id, child_joint_id |

## Usage
```bash
ros2 launch hiros_mvn_converter default.launch.py
```

## Origin & Modifications
Original package by Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)), released under the Apache License 2.0 ([LICENSE](LICENSE)). Modified by Michael Vanuzzo to subscribe to `xsens_mvn_driver` `AngularSegmentKinematics` and `LinearSegmentKinematics` topics and support `override_skeleton_frame`.
