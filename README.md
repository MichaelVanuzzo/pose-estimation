# Installation Guide

## Requirements

This package has been tested on the following configurations:

- **Operating Systems**: Ubuntu 22.04, Ubuntu 24.04
- **ROS2 Versions**: Humble, Jazzy

---

## Installation Steps

### 1. Install XSens Libraries

1. Download and install the [XSens MT Software for Linux](https://www.xsens.com/software-downloads) from the official website.
2. Add the following line to your `~/.bashrc` file to configure the library path:

   ```bash
   export LD_LIBRARY_PATH=/usr/local/xsens/lib:$LD_LIBRARY_PATH
   ```

---

### 2. Install Azure Kinect Libraries

The installation script provided in this package can also be used to set up the Azure Kinect (K4A) libraries. Follow these steps:

1. Run the script with the `--k4a` flag:

   ```bash
   ./lib_installer.sh --k4a
   ```

2. The script will:
   - Download the required Azure Kinect packages.
   - Install all necessary dependencies.
   - Configure the required **udev rules** for Azure Kinect devices.

3. Verify the installation by running the following command in the terminal:

   ```bash
   k4abt_simple_3d_viewer
   ```

4. Install `image_proc` for ROS2

To use the **image_proc** package with ROS2 Humble/Jazzy, install it by running:

```bash
sudo apt install ros-humble-image-proc
```

```bash
sudo apt install ros-jazzy-image-proc
```

---

### 3. Install Apriltag Dependencies

To enable the use of **Apriltag**, follow the steps below::

1. Initialize and update the submodules in the repository:

   ```bash
   git submodule init
   git submodule update
   ```

2. Install the additional dependencies required by Apriltag using the following command:

   ```bash
   rosdep install --from-paths src --ignore-src -r -y
   ```

---

## `lib_installer.sh` Script Overview

The `lib_installer.sh` script is a versatile tool designed to simplify the installation of various libraries and dependencies. It supports the following features:

- **Azure Kinect (K4A) Libraries**: Installs all required packages and sets up udev rules for Azure Kinect devices.
- **XSens MTw Libraries**: Automates the installation of the XSens MT Software Suite and configures the environment for proper usage.
- **Franka Emika Panda Libraries**: Installs and builds the necessary libraries for the Franka Emika Panda robotic arm.

---

### Script Usage

Run the script with the appropriate flags to install the desired libraries:

- `--k4a`: Installs Azure Kinect libraries.
- `--mtw`: Installs XSens MTw libraries.
- `--panda`: Installs Franka Emika Panda libraries.
- `--all`: Installs all supported libraries.

Example:

```bash
./lib_installer.sh --all
```

---

### Notes

- Ensure you have the necessary permissions to execute the script. If not, make it executable by running:

  ```bash
  chmod +x lib_installer.sh
  ```

- For troubleshooting or additional details, refer to the documentation provided with the script.
