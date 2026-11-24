# Hi-ROS Skeleton Publisher

Extracts and publishes a single [Skeleton](https://github.com/HiROS-unipd/skeleton_msgs) from a [SkeletonGroup](https://github.com/HiROS-unipd/skeleton_msgs).

| Criterion      | Description                                                  |
| -------------- | ------------------------------------------------------------ |
| `match_id`     | Publish the skeleton with id == 'id'                         |
| `closest_to`   | Publish the skeleton that is closest to frame 'frame'        |
| `at_pos`       | Publish the skeleton at position 'idx'                       |
| `max_id`       | Publish the skeleton with maximum id                         |
| `max_conf`     | Publish the skeleton with maximum confidence                 |
| `max_markers`  | Publish the skeleton with maximum number of markers          |
| `max_links`    | Publish the skeleton with maximum number of links            |
| `min_id`       | Publish the skeleton with minimum id                         |
| `min_conf`     | Publish the skeleton with minimum confidence                 |
| `min_markers`  | Publish the skeleton with minimum number of markers          |
| `min_links`    | Publish the skeleton with minimum number of links            |
| `among_ids`    | Publish the skeleton with id matching multiple 'ids'         |


## Dependencies
* [Hi-ROS Skeleton Messages](https://github.com/hiros-unipd/skeleton_msgs)


## Parameters
| Parameter      | Description                                                  |
| -------------- | ------------------------------------------------------------ |
| `input_topic`  | Input SkeletonGroup                                          |
| `output_topic` | Output Skeleton topic                                        |
| `criterion`    | Criterion to use for the Skeleton extraction                 |
| `id`           | Used for `match_id`                                          |
| `frame`        | Used for `closest_to`                                        |
| `idx`          | Used for `at_pos`                                            |
| `ids`          | Used for `among_ids`                                         |
| `publish_tfs`  | Set if marker and link transforms should be published as TFs |
| `skeleton_id`  | Optional override ID for the published skeleton (`-1` keeps original) |


## Usage
```
ros2 launch hiros_skeleton_publisher default.launch.py
```
