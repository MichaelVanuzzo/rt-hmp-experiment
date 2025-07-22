# RT HMP EXPERIMENT

## Parameters

| Parameter             | Description                                                                   |
| --------------------- | ----------------------------------------------------------------------------- |
| `input_topic`         | Input SkeletonGroup topic describing the subject's pose                       |
| `output_topic`        | Output MarkerArray topic showing the defined boxes                            |
| `marker_id`           | ID of the marker to be tracked for identify wheter it is insde a box or not   |
| `buffer_max_dt`       | Max delta t between the first and last elements of the buffer                 |
| `buffer_min_elements` | Minimum number of elements that the buffer must contain                       |
| `max_std`             | Max standard deviation to consider the tracked marker in a static position    |
| `config/boxes`        | Boxes configuration: boxes_frame_id, ID, bottom_left_corner, top_right_corner |

## Usage

``` bash
ros2 launch rt_hmp_experiment default.launch.py
```
