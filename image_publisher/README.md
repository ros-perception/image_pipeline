# image_publisher

`image_publisher` publishes an image file, a video file or a camera device as a ROS 2 image topic (`image_raw`), together with a matching `camera_info`.
It is useful to test image processing nodes without a real camera.

```console
ros2 run image_publisher image_publisher_node /path/to/image.png --ros-args -p publish_rate:=5.0
```

The same node is available as the `image_publisher::ImagePublisher` component:

```python
ComposableNode(
    package='image_publisher',
    plugin='image_publisher::ImagePublisher',
    parameters=[{'filename': '/path/to/video.avi',
                 'camera_info_url': 'file:///path/to/calibration.yaml'}],
)
```

## Documentation

The full documentation, including all the parameters and tutorials, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/lyrical/image_publisher/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/image_publisher/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/image_publisher/index.html`.
