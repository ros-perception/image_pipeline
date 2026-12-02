camera_calibration
==================

``camera_calibration`` calibrates monocular and stereo cameras with a checkerboard.
It computes the intrinsics of each camera (the focal lengths, the principal point and the lens distortion) and, for a stereo camera, the position of the two cameras relative to each other.
The result is the ``camera_info`` of each camera, which `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_ and `stereo_image_proc <https://docs.ros.org/en/rolling/p/stereo_image_proc/>`_ need to rectify the images.
It uses the `OpenCV camera calibration <https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html>`_.

For a camera that publishes ``/my_camera/image_raw`` and provides the ``/my_camera/set_camera_info`` service, with an 8x6 checkerboard of 108 mm squares:

.. code-block:: console

   $ ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 --ros-args \
       -r image:=/my_camera/image_raw -r camera/set_camera_info:=/my_camera/set_camera_info

.. image:: images/mono_1.png
   :alt: the calibration window, with a detected checkerboard and the CALIBRATE button enabled

Follow :doc:`tutorial_mono` or :doc:`tutorial_stereo` to calibrate a camera step by step, and see :doc:`components` for all the options.

.. toctree::
   :maxdepth: 2

   self
   tutorial_mono
   tutorial_stereo
   components
   api
   Package information </standards>

1. Executables
--------------

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Executable
     - Description
   * - :ref:`cameracalibrator`
     - Calibrates a monocular or stereo camera from its live images, in a window.
   * - :ref:`cameracheck`
     - Checks the calibration of a camera from its rectified images.
   * - :ref:`tarfile_calibration`
     - Calibrates a camera again from the images saved by ``cameracalibrator``, without the camera.

2. The calibration target
-------------------------

The default target is a checkerboard.
Its size is given by the number of *interior corners* in each direction, not the number of squares: a checkerboard of 9x7 squares has 8x6 interior corners, so ``--size 8x6``.
``--square`` is the side of a square, in meters.

* Print the checkerboard as large as possible, and fix it to something flat and rigid. A bent board gives a wrong calibration.
* Measure the squares after printing: the printer may have scaled the checkerboard.
* Leave a white border around the checkerboard: OpenCV needs it to detect the checkerboard.

Several targets of different sizes can be used at the same time: give one ``--size`` and one ``--square`` per target.

Without ``--size`` and ``--square``, ``cameracalibrator`` looks for an 8x6 checkerboard with 108 mm squares.

Other targets are selected with ``--pattern``:

* ``--pattern circles``: a grid of black circles on white. ``--size`` is the number of circles in each direction, for example ``7x6``, and ``--square`` the distance between the centers of two neighbor circles.
* ``--pattern acircles``: an asymmetric grid of circles, where every other row is shifted by half a column, as in the OpenCV calibration patterns.
  ``--size`` is the number of circles per row and the number of rows, for example ``4x11``.
  ``--square`` is the distance between two consecutive rows, which is half the distance between two circles of the same row.
* ``--pattern charuco``: a ChArUco board, a checkerboard with ArUco markers in its white squares. ``--size`` is the number of *squares* in each direction, for example ``9x7``, ``--square`` their side, ``--charuco_marker_size`` the side of the markers, and ``--aruco_dict`` their dictionary, for example ``5x5_250``.
  ChArUco boards are detected even when they are partly out of the image.
  ChArUco boards only work with monocular pinhole cameras, see :ref:`known-issues`.

.. _fisheye-cameras:

3. Fisheye cameras
------------------

For a fisheye camera, set the **Camera type** slider of the calibration window to 1 before clicking **CALIBRATE**, and add ``--fisheye-recompute-extrinsicsts`` to the options:

.. code-block:: console

   $ ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 --fisheye-recompute-extrinsicsts --ros-args \
       -r image:=/my_camera/image_raw -r camera/set_camera_info:=/my_camera/set_camera_info

Without ``--fisheye-recompute-extrinsicsts``, the OpenCV fisheye calibration does not converge, and gives wrong distortion coefficients, without any error.
The calibration has 4 distortion coefficients, and the distortion model of the ``camera_info`` is ``equidistant``.

4. Where the calibration goes
-----------------------------

``cameracalibrator`` gives the calibration in three ways:

* In the terminal, when the calibration is done: the matrices ``D``, ``K``, ``R`` and ``P`` of the ``camera_info``, and the same calibration in the text format of the OST calibration tool.
* With **SAVE**, in ``/tmp/calibrationdata.tar.gz``: the images used for the calibration, and the calibration as YAML files, ``ost.yaml`` for a monocular camera, ``left.yaml`` and ``right.yaml`` for a stereo camera.
  These YAML files can be loaded by most camera drivers, with their ``camera_info_url`` parameter, for example ``file:///path/to/ost.yaml``.
* With **COMMIT**, to the camera driver, with its ``set_camera_info`` service.
  Drivers that use ``camera_info_manager`` store the calibration in the file of their ``camera_info_url``, and publish it in their ``camera_info`` from then on.

The YAML files contain the name of the camera, set with ``--camera_name``: ``narrow_stereo`` by default, and ``narrow_stereo/left`` and ``narrow_stereo/right`` for a stereo camera.
``camera_info_manager`` warns if it does not match the name of the camera it loads the file for, but uses the calibration anyway.

The distortion model of the ``camera_info`` is ``plumb_bob`` for a pinhole camera with up to 3 radial distortion coefficients (``--k-coefficients``, 2 by default), ``rational_polynomial`` with more, and ``equidistant`` for a fisheye camera.
See `the camera_info documentation <https://docs.ros.org/en/rolling/p/image_pipeline/camera_info.html>`_ for the meaning of each matrix.

.. _known-issues:

5. Known issues
---------------

* **ChArUco boards only work with monocular pinhole cameras.**
  With a stereo camera, ``cameracalibrator`` only takes a sample when all the corners of the board are detected in both images, which is rare, so **CALIBRATE** may never be enabled.
  ``tarfile_calibration`` only supports checkerboards.
  With a fisheye camera, the calibration raises ``NotImplementedError``.
  The calibration options, like ``--k-coefficients``, are ignored with ChArUco boards.
* **The stereo calibration of fisheye cameras gives a wrong projection matrix P.**
  The intrinsics, the distortion and the baseline are right, but the rotation ``R`` is applied a second time in ``P``.
  The epipolar error shown after the calibration is about 0.5 pixels instead of 0.05 with a pinhole camera, and the stereo measurements based on the ``camera_info`` are wrong: ``cameracheck`` measures squares about 30% too small.
* **cameracheck crashes with a monocular camera** on the first image where it finds the checkerboard, with ``AttributeError: module 'numpy' has no attribute 'product'``.
  ``numpy.product`` was removed in NumPy 2.
  The stereo mode works.
* **tarfile_calibration --upload fails** with ``AttributeError: module 'rclpy' has no attribute 'ServiceProxy'``.
  Load the YAML files of the archive in the driver instead.
* **COMMIT blocks cameracalibrator if the camera has no set_camera_info service**, for example with ``--no-service-check``: the window stops responding, and ``Ctrl+C`` does not stop it.
  Stop it with ``pkill -9 -f cameracalibrator``, and use **SAVE** instead of **COMMIT** with such cameras.
