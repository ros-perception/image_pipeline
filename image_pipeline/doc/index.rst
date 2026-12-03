image_pipeline
==============

The ``image_pipeline`` stack sits between a camera driver and vision algorithms.
It processes the raw images of a camera into what the algorithms need: rectified monochrome and color images, disparity images, depth images and point clouds.
It also calibrates the cameras, and shows and saves images.

The ``image_pipeline`` package itself has no code: it depends on all the packages of the stack, to install them at once.

.. code-block:: console

   $ sudo apt install ros-rolling-image-pipeline

.. toctree::
   :maxdepth: 2

   self
   camera_info
   tutorials
   changelog
   Package information </standards>

1. Packages
-----------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Package
     - Description
   * - `camera_calibration <https://docs.ros.org/en/rolling/p/camera_calibration/>`_
     - Calibrates monocular and stereo cameras with a checkerboard, and computes their camera info.
       See :ref:`Camera Info` for the meaning of the calibration.
   * - `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_
     - Debayers the raw images of a camera to color and monochrome, and rectifies them: removes the lens distortion.
       Also resizes, crops and decimates images.
   * - `stereo_image_proc <https://docs.ros.org/en/rolling/p/stereo_image_proc/>`_
     - Does what ``image_proc`` does for both cameras of a stereo camera, and computes disparity images and point clouds.
   * - `depth_image_proc <https://docs.ros.org/en/rolling/p/depth_image_proc/>`_
     - Processes depth images, from RGB-D cameras like the Kinect or the RealSense, or time-of-flight cameras: point clouds, registration, conversions.
   * - `image_view <https://docs.ros.org/en/rolling/p/image_view/>`_
     - Shows images, stereo pairs and disparity images, and saves images and videos. A lightweight alternative to ``rviz2`` and ``rqt_image_view``.
   * - `image_publisher <https://docs.ros.org/en/rolling/p/image_publisher/>`_
     - Publishes an image file, a video or a webcam as a camera, with its camera info. Useful for testing.
   * - `image_rotate <https://docs.ros.org/en/rolling/p/image_rotate/>`_
     - Rotates and flips images.
   * - `tracetools_image_pipeline <https://docs.ros.org/en/rolling/p/tracetools_image_pipeline/>`_
     - Tracepoints for tracing the components with ``ros2_tracing``.

2. A typical pipeline
---------------------

For a monocular camera:

1. The camera driver publishes ``image_raw``, and ``camera_info`` with the calibration of the camera, computed once with ``camera_calibration``.
2. ``image_proc`` debayers ``image_raw`` to ``image_mono`` and ``image_color``, and rectifies them to ``image_rect`` and ``image_rect_color``.
3. Vision algorithms use the rectified images, and ``image_view`` shows them.

For a stereo camera, ``stereo_image_proc`` does the same for the left and right cameras, and adds ``disparity`` and ``points2``.
For an RGB-D camera, ``depth_image_proc`` converts the depth image to ``points``.

3. Conventions
--------------

All the packages follow the same conventions:

* **Components**: the C++ nodes are components, which can be loaded in a container to avoid copying the images between processes, and are also available as executables.
* **Camera info**: the camera info of an image is next to it, in the same namespace: see :ref:`Remapping camera_info Topics`.
* **Lazy subscriptions**: most components only subscribe to their inputs while something subscribes to their outputs.
* **Image transport**: images are published and received with ``image_transport``, so compressed transports can be used, with the ``image_transport`` parameter, and ``depth_image_transport`` for depth images.
* **QoS**: the QoS of the publishers can be changed with QoS overrides: see :ref:`Using QoS Overrides`.
