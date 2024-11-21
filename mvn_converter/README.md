# Hi-ROS Xsens MVN Converter

Convert segment kinematics and/or tracker kinematics estimated by the [Xsens MVN Driver](https://github.com/WEM-Platform/xsens_mvn_driver) into [StampedSkeleton](https://github.com/hiros-unipd/skeleton_msgs) messages.

## Dependencies
* [Xsens MVN Driver](https://github.com/WEM-Platform/xsens_mvn_driver)
* [Hi-ROS Skeleton Messages](https://github.com/hiros-unipd/skeleton_msgs)


## Parameters
| Parameter                               | Description                                                  |
| --------------------------------------- | ------------------------------------------------------------ |
| `input_linear_segment_kinematics_topic` | Input LinearSegmentKinematics topic published by the Xsens MVN Driver |
| `input_tracker_kinematics_topic`        | Input TrackerKinematics topic published by the Xsens MVN Driver |
| `output_topic`                          | Output SkeletonGroup topic                                   |
| `use_linear_segment_kinematics`         | Set if linear segment kinematics data should be used         |
| `use_tracker_kinematics`                | Set if tracker kinematics data should be used                |
| `publish_skeletons`                     | Set if body poses should be published as StampedSkeleton messages |
| `publish_tfs`                           | Set if body poses should be published as ROS tfs             |
| `skeleton_id`                           | ID to assing to the Skeleton                                 |
| `publish_in_global_reference_frame`     | Set if the body poses should be published with respect to a global reference frame |
| `global_reference_frame`                | Global reference frame name                                  |
| `config/joints_config`                  | Joints configuration: name and ID                            |
| `config/links_config`                   | Links configuration: ID, name, parent_joint_id, child_joint_id, has_orientation |


## Usage
```
ros2 launch hiros_mvn_converter default.launch.py
```
