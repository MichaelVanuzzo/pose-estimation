# Xsens MVN Driver

ROS 2 UDP driver node that receives motion capture datagrams from Xsens MVN Analyze/Animate and publishes segment kinematics, joint angles, trackers, center of mass, and virtual markers.

## Requirements

Tested on Ubuntu 22.04 and 24.04:
- ROS 2 Humble or Jazzy
- [Xsens MT Software Suite for Linux](https://www.xsens.com/software-downloads) (`LD_LIBRARY_PATH=/usr/local/xsens/lib:$LD_LIBRARY_PATH`)

## Parameters

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `port` | `9763` | UDP port matching the Xsens MVN Network Streamer setting |
| `host_destination` | `127.0.0.1` | IP address of the receiving machine configured in Xsens MVN |
| `frame_id_string` | `world` | Reference frame ID set in published message headers |
| `publish_angular_segment_kinematics` | `true` | Enable `AngularSegmentKinematics` publishing |
| `publish_linear_segment_kinematics` | `true` | Enable `LinearSegmentKinematics` publishing |
| `publish_center_of_mass` | `true` | Enable `CenterOfMass` publishing |
| `publish_character_metadata` | `true` | Enable `CharacterMetadata` publishing |
| `publish_joint_angles` | `true` | Enable `JointAngles` publishing |
| `publish_tracker_kinematics` | `true` | Enable `TrackerKinematics` publishing |
| `publish_virtual_marker_set` | `true` | Enable `VirtualMarkerSet` publishing |
| `topic_*` | *(see `default.launch.py`)* | Topic suffix published under `<namespace>/suit<avatar_id>/<topic>` |

## Usage

```bash
ros2 launch xsens_mvn_driver default.launch.py
```

For full multi-sensor integration with `hiros_mvn_converter`, see [`pose-estimation-launch`](https://github.com/MichaelVanuzzo/pose-estimation-launch).

## License

Apache License 2.0; see [LICENSE](LICENSE). Low-level datagram parsers retain their original public-domain copyright notices.
