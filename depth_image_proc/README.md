# depth_image_proc

`depth_image_proc` processes depth images, as produced by RGB-D cameras, time-of-flight cameras or stereo cameras.
It converts depth images to point clouds, with or without color, to disparity images and between units, and registers a depth image to another camera.

For a camera that publishes `/camera/depth/image_rect` and `/camera/depth/camera_info`:

```console
ros2 run depth_image_proc point_cloud_xyz_node --ros-args -r image_rect:=/camera/depth/image_rect -r points:=/camera/depth/points
```

| Component | Executable | Topics |
| --- | --- | --- |
| `depth_image_proc::PointCloudXyzNode` | `point_cloud_xyz_node` | `image_rect` + `camera_info` → `points` |
| `depth_image_proc::PointCloudXyzrgbNode` | `point_cloud_xyzrgb_node` | `depth_registered/image_rect` + `rgb/image_rect_color` + `rgb/camera_info` → `points` |
| `depth_image_proc::PointCloudXyziNode` | `point_cloud_xyzi_node` | `depth/image_rect` + `intensity/image_rect` + `intensity/camera_info` → `points` |
| `depth_image_proc::PointCloudXyzRadialNode` | `point_cloud_xyz_radial_node` | `depth/image_raw` + `depth/camera_info` → `points` |
| `depth_image_proc::PointCloudXyzrgbRadialNode` | `point_cloud_xyzrgb_radial_node` | `depth/image_raw` + `rgb/image_raw` + `rgb/camera_info` → `points` |
| `depth_image_proc::PointCloudXyziRadialNode` | `point_cloud_xyzi_radial_node` | `depth/image_raw` + `intensity/image_raw` + `intensity/camera_info` → `points` |
| `depth_image_proc::RegisterNode` | `register_node` | `depth/image_rect` + `depth/camera_info` + `rgb/camera_info` → `depth_registered/image_rect` + `depth_registered/camera_info` |
| `depth_image_proc::ConvertMetricNode` | `convert_metric_node` | `image_raw` → `image` |
| `depth_image_proc::DisparityNode` | `disparity_node` | `left/image_rect` + `right/camera_info` → `left/disparity` |
| `depth_image_proc::CropForemostNode` | `crop_foremost_node` | `image_raw` → `image` |

## Documentation

The full documentation, including all the parameters and a tutorial on a recorded RGB-D camera, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/depth_image_proc/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/depth_image_proc/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/depth_image_proc/index.html`.
