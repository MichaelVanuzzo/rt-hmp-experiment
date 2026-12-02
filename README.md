# rt_hmp_experiment

ROS 2 nodes, launch files, and workspace zone configurations for the physical Human-Robot Collaboration (HRC) assembly task-triggering experiment in the [**RT-HMP**](https://github.com/MichaelVanuzzo/rt-hmp) (Real-Time Human Motion Prediction) framework.

This package implements all three control strategies compared in the paper (Section V-B, Table III):

1. **PE Baseline (`rt_experiment`)**: evaluates sustained hand presence inside interaction zones using only measured SMPL skeletons (`/pose_estimation/xsens2smpl/skeleton`).
2. **Complete RT-HMP (`rt_hmp_experiment`, `enable_aggregation:=true`)**: evaluates a forward-shifted window combining overlapping sliding-window predictions from `/pose_prediction/skeleton_group` via inverse-horizon weighted temporal aggregation (`w_l = 1 / (1 + l)`).
3. **RT-HMP without Aggregation (`rt_hmp_experiment`, `enable_aggregation:=false`)**: ablation mode evaluating only the latest predicted sequence without temporal aggregation across invocations.

## Dependencies

- ROS 2 (tested with Humble and Jazzy) with `rclcpp`, `std_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`, `geometry_msgs`, `visualization_msgs`
- `hiros_skeleton_msgs` (from [`pose-estimation`](https://github.com/MichaelVanuzzo/pose-estimation))

## Nodes

### `rt_hmp_experiment` (`ControllerHMP` + `BufferHMP`)
Subscribes to predicted `hiros_skeleton_msgs/SkeletonGroup` sequences, aggregates tracked hand keypoints over a forward-shifted horizon window, publishes 3D interaction zone markers (`visualization_msgs/MarkerArray`), and emits robot task trigger commands (`std_msgs/String`) when sustained presence is detected.

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `input_topic` | `/pose_prediction/skeleton_group` | Input `hiros_skeleton_msgs/SkeletonGroup` topic. |
| `output_topic` | `/experiment` | Output `visualization_msgs/MarkerArray` topic for boxes and tracked keypoints. |
| `trigger_topic` | `/trigger_task` | Output `std_msgs/String` topic for triggered robot commands (`first`, `bar`, `screwdriver`, `tape`). |
| `hmp_processing_framerate` | `25` | Prediction rate `f_P` (Hz). |
| `predicted_frames` | `25` | Number of predicted future frames per sequence. |
| `prediction_horizon` | `0.35` | Center of the forward-shifted evaluation window (seconds). |
| `max_dt` | `0.5` | Half-width of the temporal evaluation window around `prediction_horizon` (seconds). |
| `enable_aggregation` | `true` | Enable weighted aggregation across overlapping predictions (`false` reproduces the `RT-HMP w/o Agg` ablation). |
| `marker_id` | `[22, 23]` | SMPL hand marker IDs tracked for zone presence. |
| `max_std` | `1.0` | Maximum allowed spatial standard deviation (m) of aggregated positions to accept a trigger. |
| `reset_trigger_time` | `10` | Cooldown period (seconds) before a trigger zone can fire again. |
| `config/boxes.yaml` | *(loaded via YAML)* | `boxes_frame_id` and 3D bounding boxes (obstacles `id < 0`, objects `0 <= id < 100`, trigger zones `id >= 100`). |

### `rt_experiment` (`Controller` + `Buffer`)
PE-only baseline node subscribing to `hiros_skeleton_msgs/StampedSkeleton` (`/pose_estimation/xsens2smpl/skeleton`) and applying the sustained-presence rule over recent measured poses (`buffer_max_dt`, `buffer_min_elements`, `max_std`).

## Usage

Build inside your ROS 2 workspace:

```bash
colcon build --packages-select rt_hmp_experiment --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Live Execution

- **Complete RT-HMP (with prediction aggregation)**:
  ```bash
  ros2 launch rt_hmp_experiment hmp_default.launch.py
  ```
- **RT-HMP without aggregation (Table III ablation)**:
  ```bash
  ros2 launch rt_hmp_experiment hmp_default.launch.py enable_aggregation:=false
  ```
- **PE-only baseline**:
  ```bash
  ros2 launch rt_hmp_experiment default.launch.py
  ```
- **RViz2 visualization**:
  ```bash
  ros2 launch rt_hmp_experiment rviz2.launch.py
  ```

### ROS 2 Bag Replay (`use_sim_time:=true`)

Use `use_sim_time:=true` on `hmp_default.launch.py` / `default.launch.py` (or the convenience launch files `hmp_overwrite_time.launch.py` and `overwrite_time.launch.py`, which already enable `use_sim_time`):

```bash
ros2 launch rt_hmp_experiment hmp_overwrite_time.launch.py
# Or, for the PE-only baseline on a bag:
ros2 launch rt_hmp_experiment overwrite_time.launch.py
```

When running both PE and RT-HMP concurrently on the same bag, override `trigger_topic` and `output_topic`:

```bash
ros2 launch rt_hmp_experiment hmp_overwrite_time.launch.py \
  trigger_topic:=/trigger_task_pp \
  output_topic:=/experiment/pp
```

## Citation

If you use this package or the RT-HMP framework, please cite:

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

## License

Apache License 2.0; see [LICENSE](LICENSE).
