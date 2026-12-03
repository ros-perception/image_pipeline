depth_image_proc
================

``depth_image_proc`` processes depth images, as produced by RGB-D cameras like the Kinect, the Intel RealSense or the Orbbec Astra, by time-of-flight cameras, or by stereo cameras.
It converts depth images to point clouds, with or without color, to disparity images and between units, and registers a depth image to another camera.
It does for depth images what `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_ does for color and monochrome images.

|rgb| |cloud|

.. |rgb| image:: images/tum_rgb.jpg
   :width: 49%

.. |cloud| image:: images/tum_points_xyzrgb.png
   :width: 49%

On the left, the color image of a Kinect. On the right, the colored point cloud computed by ``PointCloudXyzrgbNode`` from its depth and color images.

For a camera that publishes ``/camera/depth/image_rect`` and ``/camera/depth/camera_info``:

.. code-block:: console

   $ ros2 run depth_image_proc point_cloud_xyz_node --ros-args \
       -r image_rect:=/camera/depth/image_rect -r points:=/camera/depth/points

See :doc:`tutorials` to get started with a recorded camera, and :doc:`components` for the topics and parameters of each component.

.. toctree::
   :maxdepth: 2

   self
   components
   tutorials
   references
   Package information </standards>

1. Components
-------------

Every component is also available as an executable, which runs it alone in its own process.

.. list-table::
   :header-rows: 1
   :widths: 35 30 35

   * - Component
     - Executable
     - Description
   * - :ref:`depth_image_proc::PointCloudXyzNode <PointCloudXyzNode>`
     - ``point_cloud_xyz_node``
     - Depth image to point cloud.
   * - :ref:`depth_image_proc::PointCloudXyzrgbNode <PointCloudXyzrgbNode>`
     - ``point_cloud_xyzrgb_node``
     - Depth image and color image to colored point cloud.
   * - :ref:`depth_image_proc::PointCloudXyziNode <PointCloudXyziNode>`
     - ``point_cloud_xyzi_node``
     - Depth image and intensity image to point cloud with intensity.
   * - :ref:`depth_image_proc::PointCloudXyzRadialNode <PointCloudXyzRadialNode>`
     - ``point_cloud_xyz_radial_node``
     - Radial depth image to point cloud.
   * - :ref:`depth_image_proc::PointCloudXyzrgbRadialNode <PointCloudXyzrgbRadialNode>`
     - ``point_cloud_xyzrgb_radial_node``
     - Radial depth image and color image to colored point cloud.
   * - :ref:`depth_image_proc::PointCloudXyziRadialNode <PointCloudXyziRadialNode>`
     - ``point_cloud_xyzi_radial_node``
     - Radial depth image and intensity image to point cloud with intensity.
   * - :ref:`depth_image_proc::RegisterNode <RegisterNode>`
     - ``register_node``
     - Reprojects a depth image into another camera.
   * - :ref:`depth_image_proc::ConvertMetricNode <ConvertMetricNode>`
     - ``convert_metric_node``
     - Converts a depth image between millimeters and meters.
   * - :ref:`depth_image_proc::DisparityNode <DisparityNode>`
     - ``disparity_node``
     - Depth image to disparity image.
   * - :ref:`depth_image_proc::CropForemostNode <CropForemostNode>`
     - ``crop_foremost_node``
     - Keeps only the closest object of a depth image.

The default node name of each executable is the name of its class, for example ``PointCloudXyzNode``.
Set another name with ``-r __node:=<name>``, or with the ``name`` of a ``ComposableNode`` in a launch file.

All the components are lazy: they only subscribe to their inputs while something subscribes to their output.

2. Depth images
---------------

`REP 118 <https://www.ros.org/reps/rep-0118.html>`_ defines two encodings for depth images, and all the components accept both:

* ``32FC1``: the depth in meters, as a float. Pixels without a measurement are ``NaN``.
* ``16UC1``: the depth in millimeters, as an unsigned integer. Pixels without a measurement are 0.
  This is the native format of OpenNI cameras, and using it directly saves a conversion.

``PointCloudXyzNode`` also accepts ``mono16``, which it reads like ``16UC1``.

The depth of a pixel is the z coordinate of its point, the distance along the optical axis.
The radial components take a *radial* depth image instead, as produced by some time-of-flight cameras: each pixel is the distance from the camera center to the point, along the ray of the pixel.

3. Registration and frames
--------------------------

An RGB-D camera has two cameras a few centimeters apart: a depth camera and a color camera.
To combine their images pixel by pixel, for example to color a point cloud, the depth image must first be *registered* to the color camera: reprojected into the frame and the image of the color camera.

* Most RGB-D drivers can publish a registered depth image, for example ``aligned_depth_to_color`` with the RealSense driver.
* If the driver does not, use :ref:`RegisterNode`. It needs the calibration of both cameras, and the transform between them from tf.

``PointCloudXyzrgbNode`` takes a depth image registered to the color camera.

The point clouds are in the frame of the depth image, the ``frame_id`` of its header.
It is an optical frame: x to the right, y down, and z forward, along the optical axis.

4. Launch files
---------------

The ``launch`` directory has one example launch file for each component, with an Intel RealSense camera.
They start the ``realsense2_camera`` driver, the component, and RViz, and must be adapted to other cameras.
See :ref:`composition` to write your own.

.. _known-issues:

5. Known issues
---------------

* **PointCloudXyzrgbNode and PointCloudXyzrgbRadialNode publish nothing if the color image and the depth image have different sizes.**
  They log ``Depth resolution (...) does not match RGB resolution (...)``, with the size of the depth image twice.
  Resize the color image, for example with ``image_proc::ResizeNode``, or register the depth image with ``RegisterNode``, which gives it the size of the color image.
* **PointCloudXyziNode converts mono16 intensity images to mono8**, so the intensity of the points is divided by 256.
* **register.launch.py does not remap depth/camera_info**, so ``RegisterNode`` does not receive the camera info of the depth camera, and publishes nothing.
