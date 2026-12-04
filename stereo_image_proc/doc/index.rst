stereo_image_proc
=================

``stereo_image_proc`` processes the images of a stereo camera, a pair of calibrated cameras side by side.
It computes a disparity image, how much each point moves between the left and the right image, and from it a point cloud.
It does for a stereo camera what `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_ does for a single camera, and uses ``image_proc`` to debayer and rectify the images of each camera.

For a stereo camera that publishes ``/my_stereo/left/image_raw``, ``/my_stereo/right/image_raw`` and their ``camera_info``:

.. code-block:: console

   $ ros2 launch stereo_image_proc stereo_image_proc.launch.py namespace:=my_stereo
   $ ros2 run image_view stereo_view --ros-args -r stereo:=/my_stereo -r image:=image_rect_color

.. image:: images/disparity_range_128.png
   :width: 50%

See :doc:`tutorials` to get started, :doc:`choosing_good_stereo_params` to tune the disparity image, and :doc:`components` for the topics and parameters of each node.

.. toctree::
   :maxdepth: 2

   self
   components
   tutorials
   choosing_good_stereo_params
   references
   Package information </standards>

1. Nodes
--------

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Executable
     - Component
     - Description
   * - ``disparity_node``
     - :ref:`stereo_image_proc::DisparityNode <DisparityNode>`
     - Computes a disparity image from the rectified left and right images.
   * - ``point_cloud_node``
     - :ref:`stereo_image_proc::PointCloudNode <PointCloudNode>`
     - Computes a point cloud from a disparity image.

There is no ``stereo_image_proc`` node as in ROS 1: use the ``stereo_image_proc.launch.py`` launch file instead.

.. _launch-file:

2. The launch file
------------------

``stereo_image_proc.launch.py`` runs the whole pipeline in one container:

* for each camera, the ``image_proc`` components that debayer and rectify the images (see `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_),
* a ``DisparityNode``, on ``left/image_rect`` and ``right/image_rect``,
* a ``PointCloudNode``, on the disparity image and ``left/image_rect_color``.

The rectification uses the stereo calibration to align the two images: the same point of the scene is on the same row in both rectified images, as shown by the red lines below.
The matcher only has to search along that row.

.. image:: images/rectified.png
   :alt: left and right rectified images, with horizontal lines through the same points

With ``namespace:=my_stereo``, it subscribes to:

* ``/my_stereo/left/image_raw`` and ``/my_stereo/left/camera_info``
* ``/my_stereo/right/image_raw`` and ``/my_stereo/right/camera_info``

and publishes:

* ``/my_stereo/left/image_mono``, ``image_color``, ``image_rect`` and ``image_rect_color``, and the same for ``right``
* ``/my_stereo/disparity`` (stereo_msgs/msg/DisparityImage)
* ``/my_stereo/points2`` (sensor_msgs/msg/PointCloud2)

All processing is on demand: each node only subscribes to its inputs while something subscribes to its outputs.
For example, no disparity is computed until something subscribes to ``disparity`` or ``points2``.

The left and right images must have the same timestamp.
If they do not, set ``approximate_sync:=true``.

The main launch arguments are:

* ``namespace`` (default: ``''``): Namespace of the stereo camera.
* ``left_namespace``, ``right_namespace`` (default: ``left``, ``right``): Namespaces of the two cameras, inside ``namespace``.
* ``approximate_sync`` (default: ``False``): Use approximate synchronization.
* ``launch_image_proc`` (default: ``True``): Run the ``image_proc`` components. Set it to ``False`` if the camera driver already publishes rectified images.
* ``container`` (default: ``''``): Load the components into this existing container, instead of starting a new one.
* ``use_color`` and ``avoid_point_cloud_padding``: Parameters of the ``PointCloudNode``.
* ``stereo_algorithm``, ``min_disparity``, ``disparity_range``, ``correlation_window_size`` and the other matching parameters of the ``DisparityNode``, with the same defaults.

Run ``ros2 launch stereo_image_proc stereo_image_proc.launch.py --show-args`` for the full list.

3. Frames
---------

The disparity image and the point cloud are in the frame of the left camera, the ``frame_id`` of its ``camera_info``.
It is an optical frame: x to the right, y down, and z forward, along the optical axis.

.. image:: images/stereo_frames.png
   :width: 40%

The distance between the two cameras, the baseline, is taken from the projection matrix ``P`` of the right ``camera_info``, which is set by the stereo calibration of `camera_calibration <https://docs.ros.org/en/rolling/p/camera_calibration/>`_.

.. _known-issues:

4. Known issues
---------------

* **Nothing is published with Fast DDS** if the camera info is published with a volatile durability, as most cameras and ``ros2 bag play`` do.
  With Fast DDS, the default middleware, the rectification nodes of ``image_proc`` ask for a transient local durability and do not receive the camera info.
  They log ``New publisher discovered on topic '.../camera_info', offering incompatible QoS``.
  This is fixed by `#1232 <https://github.com/ros-perception/image_pipeline/pull/1232>`_.
  Until then, use another middleware, for example with ``export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp``.
* **The valid_window of the disparity image is wrong.**
  ``DisparityNode`` computes it before the size of the image is known, so its width and height are huge numbers.
  Do not use it.
