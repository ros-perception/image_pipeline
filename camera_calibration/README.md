# camera_calibration

`camera_calibration` calibrates monocular and stereo cameras with a checkerboard.
It computes the `camera_info` of each camera, and sends it to the camera driver or saves it to a file.

Open the graphical interface without a launch file:

```console
ros2 run camera_calibration cameracalibrator
```

Select image topics, enter the board's inner-corner dimensions and square size,
choose an output archive, then click **Apply settings**. The controls update ROS 2
parameters. During calculation the UI shows the current stage, progress and elapsed
time. Camera upload services are optional. See [Graphical calibration](doc/interactive.rst)
for parameter names and stereo settings. Use `--opencv-ui` for the legacy interface.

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
