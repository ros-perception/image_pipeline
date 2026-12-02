# camera_calibration

`camera_calibration` calibrates monocular and stereo cameras with a checkerboard.
It computes the `camera_info` of each camera, and sends it to the camera driver or saves it to a file.

For a camera that publishes `/my_camera/image_raw` and provides the `/my_camera/set_camera_info` service, with an 8x6 checkerboard (9x7 squares) of 108 mm squares:

```console
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 --ros-args \
    -r image:=/my_camera/image_raw -r camera/set_camera_info:=/my_camera/set_camera_info
```

| Executable | Description |
| --- | --- |
| `cameracalibrator` | Calibrates a monocular or stereo camera from its live images, in a window |
| `cameracheck` | Checks the calibration of a camera from its rectified images |
| `tarfile_calibration` | Calibrates a camera again from the images saved by `cameracalibrator` |

## Documentation

The full documentation, including all the options and tutorials for monocular and stereo cameras, is in the [doc](https://github.com/ros-perception/image_pipeline/blob/rolling/camera_calibration/doc/index.rst) directory and it is published at [docs.ros.org](https://docs.ros.org/en/rolling/p/camera_calibration/).

To build it locally, [install rosdoc2](https://github.com/ros-infrastructure/rosdoc2#installation), source the workspace where `camera_calibration` is built, so that its Python API can be documented, and run:

```console
rosdoc2 build --package-path .
```

The result is written to `docs_output/camera_calibration/index.html`.
