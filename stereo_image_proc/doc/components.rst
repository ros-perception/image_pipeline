Nodes and Components
====================

Both components can be loaded in a container, which is what ``stereo_image_proc.launch.py`` does, or run as standalone nodes.

.. _DisparityNode:

stereo_image_proc::DisparityNode
--------------------------------

Computes a disparity image from a pair of rectified stereo images, with OpenCV's `block matching <https://docs.opencv.org/4.x/d9/dba/classcv_1_1StereoBM.html>`_ or `semi-global block matching <https://docs.opencv.org/4.x/d2/d85/classcv_1_1StereoSGBM.html>`_.
The images are converted to ``mono8`` before matching, so color images can be used too.
The left image, the right image and both camera infos must have the same timestamp, or close timestamps with ``approximate_sync``.
Executable: ``disparity_node``. Default node name: ``disparity_node``.

The disparity image is in the frame of the left camera info.
See :ref:`choosing_good_stereo_parameters` for how to tune the parameters.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **left/image_rect** (sensor_msgs/msg/Image): Rectified left image.
* **left/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the left camera, next to ``left/image_rect``.
* **right/image_rect** (sensor_msgs/msg/Image): Rectified right image.
* **right/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the right camera, next to ``right/image_rect``.

The camera info topics are next to the image topics: if ``left/image_rect`` is remapped to ``/my_stereo/left/image_rect_color``, the left camera info is ``/my_stereo/left/camera_info``.
Set ``use_image_transport_camera_info`` to false to remap ``left/camera_info`` and ``right/camera_info`` independently.

The node only subscribes while something subscribes to ``disparity``.

Published Topics
^^^^^^^^^^^^^^^^
* **disparity** (stereo_msgs/msg/DisparityImage): Disparity image, in pixels, as a ``32FC1`` image.
  Pixels without a match have a value lower than ``min_disparity``.

Parameters
^^^^^^^^^^

All the matching parameters can be changed at runtime, for example with ``ros2 param set`` or ``rqt_reconfigure``.

*Algorithm*

* **stereo_algorithm** (int, default: 0): Matching algorithm:

  * 0: block matching (BM), the fastest.
  * 1: semi-global block matching (SGBM), slower, but denser on surfaces with little texture.

*Search range*

* **min_disparity** (int, default: 0, from -2048 to 2048): Smallest disparity searched, in pixels.
  Raise it to see objects closer to the cameras, at the cost of far objects.
  Use a negative value if the cameras are verged (inclined toward each other).
* **disparity_range** (int, default: 64, from 32 to 4096, multiple of 16): Number of disparities searched, in pixels.
  The disparities searched are ``[min_disparity, min_disparity + disparity_range)``.
  Together with ``min_disparity``, this defines the "horopter", the range of depths seen by the matcher.

*Matching*

* **correlation_window_size** (int, default: 15, odd, from 5 to 255): Side of the square window matched between the two images, in pixels.
  Larger values give smoother and denser disparity images, but smear small details and depth discontinuities.
  Values larger than 21 are slow.
* **prefilter_size** (int, default: 9, odd, from 5 to 255): Size of the window that normalizes the brightness of the images before matching. BM only.
* **prefilter_cap** (int, default: 31, from 1 to 63): Bound on the normalized pixel values.

*Filtering*

* **uniqueness_ratio** (double, default: 15.0, from 0.0 to 100.0): Margin, in percent, by which the best match must beat the second best.
  Raise it to remove ambiguous matches. The value is truncated to an integer.
* **texture_threshold** (int, default: 10, from 0 to 10000): Minimum amount of texture in the window for a match. BM only.
* **speckle_size** (int, default: 100, from 0 to 1000): Regions of similar disparity smaller than this, in pixels, are removed as noise.
* **speckle_range** (int, default: 4, from 0 to 31): Largest difference of disparity, in pixels, between neighbors of the same region.

<<<<<<< HEAD
=======
*Semi-global block matching only*

* **sgbm_mode** (int, default: 0): Variant of SGBM:

  * 0: SGBM, 5 directions.
  * 1: HH, full 8 directions, uses much more memory.
  * 2: SGBM_3WAY, 3 directions, faster.
  * 3: HH4, 4 directions.

* **P1** (double, default: 200.0, from 0.0 to 4000.0): Penalty for a disparity change of 1 between neighbor pixels. Larger values give smoother disparity images.
* **P2** (double, default: 400.0, from 0.0 to 4000.0): Penalty for a disparity change of more than 1 between neighbor pixels. Should be larger than ``P1``: OpenCV raises it to ``P1 + 1`` otherwise.
* **disp12_max_diff** (int, default: 0, from 0 to 128): Maximum difference, in pixels, between the left-to-right and the right-to-left disparities. 0 disables the check.

*Synchronization and transport*, read only when the node starts:

* **approximate_sync** (bool, default: false): Use approximate synchronization. Set it to true if the left and right cameras do not produce images with exactly the same timestamp.
* **approximate_sync_tolerance_seconds** (double, default: 0.0): Maximum time difference between the synchronized messages, with ``approximate_sync``. 0.0 means no limit.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
  Raise it if the images arrive much later than the camera infos, for example over a slow network.
* **image_transport** (string, default: ``raw``): Transport used to subscribe to the left and right images.
* **use_image_transport_camera_info** (bool, default: true): If true, the camera info topics are next to the image topics.
  If false, the node subscribes to ``left/camera_info`` and ``right/camera_info``, which can be remapped independently.

.. _PointCloudNode:

>>>>>>> e33138c (Improve stereo image proc documentation (#1179))
stereo_image_proc::PointCloudNode
---------------------------------

Computes a point cloud from a disparity image, the camera infos of both cameras, and the rectified left image for the color.
The four messages must have the same timestamp, or close timestamps with ``approximate_sync``.
Executable: ``point_cloud_node``. Default node name: ``point_cloud_node``.

The point cloud is organized: it has the width and height of the disparity image, one point per pixel, and ``NaN`` points where there is no disparity.
It is in the frame of the disparity image, the optical frame of the left camera: x right, y down, z forward.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **disparity** (stereo_msgs/msg/DisparityImage): Disparity image, for example from ``DisparityNode``.
* **left/image_rect_color** (sensor_msgs/msg/Image): Rectified left image, for the color of the points. ``mono8``, ``rgb8`` or ``bgr8``.
* **left/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the left camera, next to ``left/image_rect_color``.
* **right/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the right camera.

The node only subscribes while something subscribes to ``points2``.

Published Topics
^^^^^^^^^^^^^^^^
* **points2** (sensor_msgs/msg/PointCloud2): Point cloud, with the fields ``x``, ``y``, ``z`` and, with ``use_color``, ``rgb``.

Parameters
^^^^^^^^^^
* **use_color** (bool, default: true): Add the ``rgb`` field, from ``left/image_rect_color``. Can be changed at runtime.
* **avoid_point_cloud_padding** (bool, default: false): Pack the fields without alignment padding.
  This halves the size of the point cloud, but some algorithms may be slower with it. Can be changed at runtime.
* **approximate_sync** (bool, default: false): Use approximate synchronization.
* **approximate_sync_tolerance_seconds** (double, default: 0.0): Maximum time difference between the synchronized messages, with ``approximate_sync``. 0.0 means no limit.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``left/image_rect_color``.
