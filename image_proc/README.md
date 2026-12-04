# image_proc

`image_proc` sits between a camera driver and the nodes that process its images.
It debayers raw images to color and monochrome and removes the lens distortion using the camera calibration.
It also provides components to resize, crop and decimate images, and to track an ArUco marker.

For a camera that publishes `/my_camera/image_raw` and `/my_camera/camera_info`:

```console
ros2 launch image_proc image_proc.launch.py namespace:=my_camera
ros2 run rqt_image_view rqt_image_view /my_camera/image_rect_color
```

| Component | Executable | Topics |
| --- | --- | --- |
| `image_proc::DebayerNode` | `debayer_node` | `image_raw` → `image_mono`, `image_color` |
| `image_proc::RectifyNode` | `rectify_node` | `image` + `camera_info` → `image_rect` |
| `image_proc::ResizeNode` | `resize_node` | `image/image_raw` + `image/camera_info` → `resize/image_raw` + `resize/camera_info` |
| `image_proc::CropDecimateNode` | `crop_decimate_node` | `in/image_raw` + `in/camera_info` → `out/image_raw` + `out/camera_info` |
| `image_proc::CropNonZeroNode` | `crop_non_zero_node` | `image_raw` → `image` |
| `image_proc::TrackMarkerNode` | `track_marker_node` | `image` + `camera_info` → `tracked_pose` |

## Documentation

The full documentation, including all the parameters and tutorials, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/image_proc/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/image_proc/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/image_proc/index.html`.
