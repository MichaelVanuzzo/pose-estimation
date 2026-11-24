# Hi-ROS K4ABT Converter

Convert the body poses estimated by the [Microsoft Azure Kinect ROS Driver](https://github.com/microsoft/Azure_Kinect_ROS_Driver), published as [MarkerArray](https://docs.ros.org/en/humble/p/visualization_msgs/msg/MarkerArray.html) messages, into [SkeletonGroup](https://github.com/HiROS-unipd/skeleton_msgs) messages.


## Dependencies
* [Hi-ROS Skeleton Messages](https://github.com/hiros-unipd/skeleton_msgs)


## Parameters
| Parameter                           | Description                                                                        |
| ----------------------------------- | ---------------------------------------------------------------------------------- |
| `input_topic`                       | Input MarkerArray topic published by the Azure Kinect ROS Driver                   |
| `output_topic`                      | Output SkeletonGroup topic                                                         |
| `publish_tfs`                       | Set if body poses should be published as ROS transforms                            |
| `publish_skeleton_group`            | Set if body poses should be published as SkeletonGroup messages                    |
| `min_confidence`                    | Minimum acceptable joint confidence                                                |
| `publish_in_global_reference_frame` | Set if the body poses should be published with respect to a global reference frame |
| `global_reference_frame`            | Global reference frame name                                                        |
| `config/joints_config`              | Joints configuration: name and ID                                                  |
| `config/links_config`               | Links configuration: ID, name, parent_joint_id, child_joint_id, has_orientation    |


## Usage
```
ros2 launch hiros_k4abt_converter default.launch.py
```

## Origin & Modifications
Original package by Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)), released under the Apache License 2.0 ([LICENSE](LICENSE)). Configuration files (`config/joints_config.yaml` and `config/links_config.yaml`) refactored for readability by Michael Vanuzzo.
