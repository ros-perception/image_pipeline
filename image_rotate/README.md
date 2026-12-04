# image_rotate

`image_rotate` rotates images, to show them in a more natural orientation than the one of the camera.

- `image_flip_node` rotates images by a multiple of 90 degrees, for example for a camera mounted upside down:

  ```console
  ros2 run image_rotate image_flip_node --ros-args \
    -r image:=/camera/image_raw -r rotated/image:=/camera_rotated/image -p rotation_steps:=2
  ```

- `image_rotate` rotates images by an angle computed from TF, so that a chosen direction, for example the up direction of the robot, points up in the image.

Both nodes publish the transform from the camera frame to the rotated frame, and are also available as components (`image_rotate::ImageFlipNode` and `image_rotate::ImageRotateNode`).
The rotated images are meant to be looked at, not to be processed further.

## Documentation

The full documentation, including all the parameters, a tutorial and the known issues, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/image_rotate/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/image_rotate/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation) and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/image_rotate/index.html`.
