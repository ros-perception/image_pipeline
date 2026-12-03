# image_view

`image_view` provides simple tools to look at image topics and to save them to files.

```console
ros2 run image_view image_view --ros-args -r image:=/camera/image_raw
```

| Executable | What it does |
| --- | --- |
| `image_view` | Shows an image topic in a window. Right-click to save the image. |
| `stereo_view` | Shows the left and right images of a stereo camera and their disparity image. |
| `disparity_view` | Shows a `stereo_msgs/msg/DisparityImage`, color-mapped. |
| `image_saver` | Saves images to files: all of them, or on request with the `save` service. |
| `video_recorder` | Records an image topic to a video file. |
| `extract_images`, `extract_images_sync` | Save images to files (currently broken, see the documentation). |

Each tool is also available as a component, for example `image_view::ImageViewNode`.

## Documentation

The full documentation, including all the parameters, tutorials and known issues, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/image_view/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/image_view/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/image_view/index.html`.
