# Hi-ROS Skeleton Visualizer

ROS 2 package to visualize a Skeleton in RViz.


## Dependencies
* [Hi-ROS Skeleton Messages](https://github.com/hiros-unipd/skeleton_msgs)


## Parameters

| Parameter                    | Description                                                                   |
| ---------------------------- | ----------------------------------------------------------------------------- |
| `seed`                       | Seed to use to generate each skeleton's color                                 |
| `lifetime`                   | Lifetime [s] of the visualized skeletons                                      |
| `alpha`                      | Alpha of the visualized skeletons                                             |
| `input_topic`                | Name of the input Skeleton topic                                              |
| `output_topic`               | Name of the output MarkerArray topic                                          |
| `publish_tfs`                | Set if skeleton link transforms should be published as ROS TFs                |


## Usage
```
ros2 launch hiros_skeleton_visualizer default.launch.py
```
