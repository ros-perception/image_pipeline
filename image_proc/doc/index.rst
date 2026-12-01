image_proc
==========

``image_proc`` sits between a camera driver and the nodes that process its images.
It converts the raw images of a camera into the images that vision algorithms expect: it debayers them to color and monochrome, and removes the lens distortion using the camera calibration.
It also provides components to resize, crop and decimate images, and to track an ArUco marker.

|raw| |color|

.. |raw| image:: images/left_raw.png
   :width: 49%

.. |color| image:: images/left_rect_color.png
   :width: 49%

On the left, the raw image of a camera, Bayer-encoded and distorted (``image_raw``).
On the right, the same image debayered and rectified (``image_rect_color``); the size of the black border depends on the calibration.

.. code-block:: console

   $ ros2 launch image_proc image_proc.launch.py namespace:=my_camera

See :doc:`components` for the topics and parameters of each component, and :doc:`tutorials` to get started.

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
   :widths: 30 22 48

   * - Component
     - Executable
     - Description
   * - :ref:`image_proc::DebayerNode <DebayerNode>`
     - ``debayer_node``
     - ``image_raw`` → ``image_mono`` and ``image_color``: converts a raw Bayer, YUV422, color or monochrome image to color and monochrome images.
   * - :ref:`image_proc::RectifyNode <RectifyNode>`
     - ``rectify_node``
     - ``image`` + ``camera_info`` → ``image_rect``: removes the lens distortion.
   * - :ref:`image_proc::ResizeNode <ResizeNode>`
     - ``resize_node``
     - ``image/image_raw`` + ``image/camera_info`` → ``resize/image_raw`` + ``resize/camera_info``: resizes an image and scales its camera info.
   * - :ref:`image_proc::CropDecimateNode <CropDecimateNode>`
     - ``crop_decimate_node``
     - ``in/image_raw`` + ``in/camera_info`` → ``out/image_raw`` + ``out/camera_info``: crops a region of interest and decimates it, and updates the camera info.
   * - :ref:`image_proc::CropNonZeroNode <CropNonZeroNode>`
     - ``crop_non_zero_node``
     - ``image_raw`` → ``image``: crops a single-channel image, for example a depth image, to its largest non-zero region.
   * - :ref:`image_proc::TrackMarkerNode <TrackMarkerNode>`
     - ``track_marker_node``
     - ``image`` + ``camera_info`` → ``tracked_pose``: detects an ArUco marker and publishes its pose.

The package also provides the ``image_proc::Processor`` C++ class, which debayers and rectifies an image in a single call, without any ROS communication.
``stereo_image_proc`` uses it to process each camera of a stereo pair.
See the :doc:`C++ API <generated/index>`.

2. Processing a camera
----------------------

Most cameras publish ``image_raw`` and ``camera_info``.
To get a color, undistorted image, the raw image is debayered by ``DebayerNode`` and then rectified by ``RectifyNode``, which uses the calibration published in ``camera_info``:

.. code-block:: text

   image_raw ───> DebayerNode ─┬─> image_mono  ───> RectifyNode ───> image_rect
                               └─> image_color ───> RectifyNode ───> image_rect_color
   camera_info ───────────────────────────────────> (both RectifyNode)

The ``image_proc.launch.py`` launch file starts this pipeline: one ``DebayerNode`` and two ``RectifyNode``, all in the same container so that images are not copied between them.
It takes two arguments:

* ``namespace``: the namespace of the camera.
  For a camera that publishes ``/my_camera/image_raw`` and ``/my_camera/camera_info``, use ``namespace:=my_camera``; the processed images are published in the same namespace, for example ``/my_camera/image_rect_color``.
* ``container``: the name of an existing component container in which to load the components, for example the container of the camera driver.
  By default, a new container named ``image_proc_container`` is started.

Rectification needs a calibrated camera:

* If the camera info is not calibrated (its ``k`` matrix is all zeros), ``RectifyNode`` logs an error and publishes nothing.
  Calibrate your camera with `camera_calibration <https://docs.ros.org/en/rolling/p/camera_calibration/>`_.
* If the camera info has no distortion (``d`` is empty or all zeros), ``RectifyNode`` publishes the input image unchanged.

``RectifyNode`` does not publish a camera info for ``image_rect``: use the ``camera_info`` of the camera, whose projection matrix ``p`` describes the rectified image.

.. _lazy-subscriptions:

3. Lazy subscriptions and QoS
-----------------------------

All the components are lazy: a component only subscribes to its input when something subscribes to one of its outputs, and unsubscribes when the last subscriber is gone.
A pipeline that nobody listens to costs nothing, but ``ros2 topic list`` shows the output topics even when nothing is published on them.
To see an image, subscribe to it, for example with ``rqt_image_view`` or ``ros2 topic echo``.

When a component subscribes to its input, it uses the reliability and durability of the publisher of that topic, if there is one, with a history depth of 5.
If there is no publisher yet, it uses the sensor data profile (best effort).

The outputs are published with the default QoS of the RMW implementation.
Their reliability, history and depth can be changed with QoS overrides, for example:

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args \
       -p qos_overrides./image_rect.publisher.reliability:=best_effort

The override only applies to the image topic: for components that publish a camera info, ``camera_info`` keeps the default QoS.

All the components use `image_transport <https://docs.ros.org/en/rolling/p/image_transport/>`_: the outputs are also published with the installed transport plugins (for example ``image_rect/compressed``), and the ``image_transport`` parameter selects the transport used to subscribe to the input (``raw`` by default).

4. Changing parameters at runtime
---------------------------------

The parameters are read only when a component starts.
``ros2 param set`` accepts a new value, but it has no effect: restart the component to change a parameter.

.. _known-issues:

5. Known issues
---------------

* **With Fast DDS, rectification after debayering does not work.**
  With ``rmw_fastrtps_cpp``, the default RMW implementation, ``image_rect`` and ``image_rect_color`` of ``image_proc.launch.py`` are never published if the camera publishes ``camera_info`` with the ``VOLATILE`` durability, which is the case of most cameras.
  The log shows ``New publisher discovered on topic '.../camera_info', offering incompatible QoS. ... DURABILITY_QOS_POLICY``.
  ``RectifyNode`` subscribes to ``camera_info`` with the QoS of the ``image_mono`` or ``image_color`` publisher of ``DebayerNode``, which is ``TRANSIENT_LOCAL`` with Fast DDS.
  It works with ``rmw_cyclonedds_cpp`` and ``rmw_zenoh_cpp``, and when ``RectifyNode`` subscribes directly to the camera.
* **ResizeNode publishes a wrong camera info if only one of** ``width`` **and** ``height`` **is set.**
  With ``use_scale:=false``, if ``width`` or ``height`` is left at ``-1``, the image keeps its original size in that direction, but the camera info gets a height or a width of ``4294967295`` and a negative focal length.
  Always set both ``width`` and ``height``.
* **The default node name of** ``crop_decimate_node`` **is** ``CropNonZeroNode``, the same as ``crop_non_zero_node``.
  Set a name explicitly, with ``--ros-args -r __node:=crop_decimate`` or with ``name=`` in a launch file.
