# pose-estimation

Collection of ROS 2 sensor drivers, skeleton converters, alignment tools, camera calibration nodes, and visualization packages used for human pose estimation in the [**RT-HMP**](https://github.com/MichaelVanuzzo/rt-hmp) (Real-Time Human Motion Prediction) framework.

## Included Packages & Provenance

| Directory | ROS 2 Package | Authors / Upstream Source | License | Status in this Repository |
| :--- | :--- | :--- | :--- | :--- |
| [`xsens_mvn_driver`](xsens_mvn_driver/README.md) | `xsens_mvn_driver` | Michael Vanuzzo | Apache-2.0 *(public-domain UDP datagram parsers)* | Original ROS 2 Humble/Jazzy driver |
| [`skeleton_msgs`](skeleton_msgs/README.md) | `hiros_skeleton_msgs` | Mattia Guidolin ([`HiROS-unipd/skeleton_msgs`](https://github.com/HiROS-unipd/skeleton_msgs)) | Apache-2.0 | ROS 2 port |
| [`skeleton_visualizer`](skeleton_visualizer/README.md) | `hiros_skeleton_visualizer` | Mattia Guidolin ([`HiROS-unipd/skeleton_visualizer`](https://github.com/HiROS-unipd/skeleton_visualizer)) | Apache-2.0 | ROS 2 port |
| [`skeleton_publisher`](skeleton_publisher/README.md) | `hiros_skeleton_publisher` | Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)) | Apache-2.0 | Unmodified |
| [`k4abt_converter`](k4abt_converter/README.md) | `hiros_k4abt_converter` | Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)) | Apache-2.0 | Modified (`config/joints_config.yaml` and `config/links_config.yaml` refactored) |
| [`mvn_converter`](mvn_converter/README.md) | `hiros_mvn_converter` | Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)) | Apache-2.0 | Modified (adapted to `xsens_mvn_driver` `AngularSegmentKinematics` / `LinearSegmentKinematics` and added `override_skeleton_frame`) |
| [`apriltag_calibration`](apriltag_calibration/README.md) | `hiros_apriltag_calibration` | Mattia Guidolin ([Hi-ROS](https://github.com/HiROS-unipd)) | Apache-2.0 | Modified (replaced custom `.srv` files with `std_srvs/srv/Trigger` and cleaned console logs) |
| [`skeleton_aligner`](skeleton_aligner/README.md) | `skeleton_aligner` | Paride Gnesotto, Mattia Guidolin ([`Human-Digital-Twin/skeleton_aligner`](https://github.com/Human-Digital-Twin/skeleton_aligner)) | Apache-2.0 | Unmodified |
| [`Azure_Kinect_ROS_Driver`](Azure_Kinect_ROS_Driver/README.md) | `azure_kinect_ros_driver` | Microsoft Corp. ([`microsoft/Azure_Kinect_ROS_Driver`](https://github.com/microsoft/Azure_Kinect_ROS_Driver)), adapted by Mattia Guidolin | MIT | Adapted for ROS 2 Humble and Jazzy (`cv_bridge.h` / `cv_bridge.hpp` compatibility) |
| `apriltag_ros` *(submodule)* | `apriltag_ros` | Christian Rauch ([`christianrauch/apriltag_ros`](https://github.com/christianrauch/apriltag_ros)) | MIT | Unmodified (pinned submodule) |
| `apriltag_msgs` *(submodule)* | `apriltag_msgs` | Christian Rauch ([`christianrauch/apriltag_msgs`](https://github.com/christianrauch/apriltag_msgs)) | MIT | Unmodified (pinned submodule) |

## Usage & Launching

This repository provides the core ROS 2 nodes and message definitions. For complete, ready-to-use launch files and step-by-step operational guides covering:

- Xsens MVN and Azure Kinect pose estimation (standalone or combined with `skeleton_aligner`),
- ROS 2 bag recording and replay for Xsens MVN, and
- Multi-camera / robot AprilTag calibration (master/slave launch files and `start_acquisition` / `stop_acquisition` services),

see the companion [**`pose-estimation-launch`**](https://github.com/MichaelVanuzzo/pose-estimation-launch) repository.

To republish a previously saved AprilTag camera calibration (`config/camera_poses.yaml` inside `hiros_apriltag_calibration`) as static TFs without recalibrating, run:

```bash
ros2 launch hiros_apriltag_calibration tf_publisher.launch.py
```

For individual node parameters and standalone launch files, refer to each sub-package's `README.md` linked in the table above.

## Requirements

This repository has been tested on:

- **Operating Systems**: Ubuntu 22.04, Ubuntu 24.04
- **ROS 2 Versions**: Humble, Jazzy

## Installation Guide

### 1. Install Xsens Libraries

1. Download and install the [Xsens MT Software Suite for Linux](https://www.xsens.com/software-downloads) from the official website.
2. Add the following line to your `~/.bashrc` file to configure the library path:

   ```bash
   export LD_LIBRARY_PATH=/usr/local/xsens/lib:$LD_LIBRARY_PATH
   ```

### 2. Install Azure Kinect Libraries

You can use the provided `lib_installer.sh` script to set up the Azure Kinect (K4A) libraries:

1. Run the script with the `--k4a` flag:

   ```bash
   ./lib_installer.sh --k4a
   ```

   This downloads and installs the required Azure Kinect packages and configures the udev rules.

2. Verify the installation with:

   ```bash
   k4abt_simple_3d_viewer
   ```

3. Install `image_proc` for your ROS 2 distribution:

   ```bash
   sudo apt install ros-humble-image-proc
   # or, on Jazzy:
   sudo apt install ros-jazzy-image-proc
   ```

### 3. Install AprilTag Submodules and ROS Dependencies

1. Initialize and update the submodules in this repository:

   ```bash
   git submodule update --init --recursive
   ```

2. Install ROS 2 dependencies with `rosdep` (from your workspace root):

   ```bash
   rosdep install --from-paths src --ignore-src -r -y
   ```

## `lib_installer.sh` Script Overview

The `lib_installer.sh` script automates installation of external hardware SDKs:

- `--k4a`: installs Azure Kinect libraries and udev rules.
- `--mtw`: installs Xsens MTw libraries and udev rules.
- `--panda`: builds and installs `libfranka` for the Franka Emika Panda robotic arm.
- `--all`: installs all supported libraries.

Make sure the script is executable before running:

```bash
chmod +x lib_installer.sh
./lib_installer.sh --all
```

## Citation & Acknowledgements

If you use this repository as part of the RT-HMP framework, please cite:

```bibtex
@article{vanuzzo2026rthmp,
  title   = {RT-HMP: A Modular and Extensible Framework for Real-Time Human Motion Prediction},
  author  = {Vanuzzo, Michael and Amadio, Fabio and Guidolin, Mattia and Ivaldi, Serena and Reggiani, Monica},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {11},
  number  = {11},
  pages   = {13207--13214},
  month   = {nov},
  year    = {2026},
  doi     = {10.1109/LRA.2026.3737043}
}
```

If you use the **Hi-ROS** packages (`hiros_*`) or **`skeleton_aligner`**, please also acknowledge the original works:

```bibtex
@article{Guidolin2023HiROS,
  title   = {Hi-ROS: Open-source multi-camera sensor fusion for real-time people tracking},
  author  = {Guidolin, Mattia and Tagliapietra, Luca and Menegatti, Emanuele and Reggiani, Monica},
  journal = {Computer Vision and Image Understanding},
  volume  = {232},
  pages   = {103694},
  year    = {2023},
  doi     = {10.1016/j.cviu.2023.103694}
}

@inproceedings{Guidolin2024Trust,
  title     = {Trust the Robot! Enabling Flexible Collaboration With Humans via Multi-Sensor Data Integration},
  author    = {Guidolin, Mattia and Berti, Nicola and Gnesotto, Paride and Battini, Daria and Reggiani, Monica},
  booktitle = {2024 IEEE 29th International Conference on Emerging Technologies and Factory Automation (ETFA)},
  pages     = {1--8},
  year      = {2024},
  doi       = {10.1109/ETFA61755.2024.10710349}
}
```

## License

Repository-level scripts and `xsens_mvn_driver` are released under the Apache License 2.0; see [LICENSE](LICENSE). All third-party packages and submodules retain their respective upstream licenses and copyright notices (`Apache-2.0` and `MIT`; see each package's `LICENSE`, `package.xml`, and modification notices).
