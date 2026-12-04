# stereo_image_proc

`stereo_image_proc` processes the images of a stereo camera.
It computes a disparity image and a point cloud from the left and right images, after debayering and rectifying them with `image_proc`.

For a stereo camera that publishes `/my_stereo/left/image_raw`, `/my_stereo/right/image_raw` and their `camera_info`:

```console
ros2 launch stereo_image_proc stereo_image_proc.launch.py namespace:=my_stereo
ros2 run image_view stereo_view --ros-args -r stereo:=/my_stereo -r image:=image_rect_color
```

The launch file publishes `/my_stereo/disparity` and `/my_stereo/points2`, and the rectified images of each camera.

| Component | Executable | Topics |
| --- | --- | --- |
| `stereo_image_proc::DisparityNode` | `disparity_node` | `left/image_rect` + `right/image_rect` + camera infos → `disparity` |
| `stereo_image_proc::PointCloudNode` | `point_cloud_node` | `disparity` + `left/image_rect_color` + camera infos → `points2` |

## Documentation

The full documentation, including all the parameters, a tutorial on a recorded stereo camera and a tutorial on choosing good stereo parameters, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/stereo_image_proc/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/stereo_image_proc/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/stereo_image_proc/index.html`.
