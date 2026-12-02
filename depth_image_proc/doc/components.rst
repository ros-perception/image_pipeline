Nodes and Components
====================

All the components can be loaded in a container, which avoids copying the images between processes (see :ref:`composition`), or run alone with their executable.
The default node name of each executable is the name of its class, for example ``PointCloudXyzNode``.

All the components are lazy: they only subscribe to their inputs while something subscribes to their output.
The QoS of their publishers can be changed with QoS overrides, see `Using QoS Overrides <https://docs.ros.org/en/rolling/p/image_pipeline/tutorials.html#using-qos-overrides>`_.

.. contents::
   :local:
   :depth: 1

.. _PointCloudXyzNode:

depth_image_proc::PointCloudXyzNode
-----------------------------------

Converts a depth image to a point cloud.
Executable: ``point_cloud_xyz_node``.

The point cloud is organized: it has the width and height of the depth image, one point per pixel, and ``NaN`` points where the depth is invalid.
It has the header of the depth image, so it is in the optical frame of the depth camera.

|depth| |cloud_xyz|

.. |depth| image:: images/depth.png
   :width: 49%

.. |cloud_xyz| image:: images/rviz_xyz.png
   :width: 49%

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image_rect** (sensor_msgs/msg/Image): Rectified depth image, ``32FC1``, ``16UC1`` or ``mono16``.
* **camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the depth camera, next to ``image_rect``: if ``image_rect`` is remapped to ``/camera/depth/image``, it is ``/camera/depth/camera_info``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y`` and ``z``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **queue_size** (int, default: 5): Depth of the subscription queue.
* **invalid_depth** (double, default: 0.0): If not 0.0, pixels without depth get this depth, in meters, instead of a ``NaN`` point.
* **max_pixels** (int, default: 100000000): Largest number of pixels of the depth image. Larger images are rejected with an error.

.. _PointCloudXyzrgbNode:

depth_image_proc::PointCloudXyzrgbNode
--------------------------------------

Combines a depth image registered to a color camera and the image of that color camera into a colored point cloud.
Executable: ``point_cloud_xyzrgb_node``.

|depth_reg| |rgb|

.. |depth_reg| image:: images/depth_reg.png
   :width: 49%

.. |rgb| image:: images/rgb.jpg
   :width: 49%

The node converts the registered depth image and the color image above into the colored point cloud below:

.. image:: images/rviz_xyzrgb.png
   :width: 60%

The depth image and the color image must have the same size, see :ref:`known-issues`.
By default, the three inputs are synchronized with approximate timestamps, as the depth camera and the color camera are usually not synchronized.
The point cloud has the header of the depth image.
If the depth image and the color image have different frames, the node logs a warning every 10 seconds, but publishes the point cloud anyway.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth_registered/image_rect** (sensor_msgs/msg/Image): Rectified depth image, registered to the color camera, ``32FC1`` or ``16UC1``.
* **rgb/image_rect_color** (sensor_msgs/msg/Image): Rectified color image.
  ``rgb8``, ``rgba8``, ``bgr8``, ``bgra8`` and ``mono8`` are used directly, other encodings are converted to ``rgb8``.
* **rgb/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the color camera, next to ``rgb/image_rect_color``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y``, ``z`` and ``rgb``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **image_transport** (string, default: ``raw``): Transport used for the color image.
* **exact_sync** (bool, default: false): Only combine messages with exactly the same timestamp.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
* **invalid_depth** (double, default: 0.0): If not 0.0, pixels without depth get this depth, in meters, instead of a ``NaN`` point.
* **max_pixels** (int, default: 100000000): Largest number of pixels of the depth image. Larger images are rejected with an error.

.. _PointCloudXyziNode:

depth_image_proc::PointCloudXyziNode
------------------------------------

Combines a depth image and an intensity image into a point cloud with intensity, for example from a time-of-flight camera.
Executable: ``point_cloud_xyzi_node``.

The intensity image must be registered to the depth image.
The three inputs are synchronized with approximate timestamps.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth/image_rect** (sensor_msgs/msg/Image): Rectified depth image, ``32FC1`` or ``16UC1``.
* **intensity/image_rect** (sensor_msgs/msg/Image): Rectified intensity image.
  It is converted to ``mono8``, so a color image can be used too (see :ref:`known-issues` for ``mono16``).
* **intensity/camera_info** (sensor_msgs/msg/CameraInfo): Camera info, next to ``intensity/image_rect``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y``, ``z`` and ``intensity``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **image_transport** (string, default: ``raw``): Transport used for the intensity image.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
* **invalid_depth** (double, default: 0.0): If not 0.0, pixels without depth get this depth, in meters, instead of a ``NaN`` point.

.. _PointCloudXyzRadialNode:

depth_image_proc::PointCloudXyzRadialNode
-----------------------------------------

Converts a radial depth image to a point cloud.
Executable: ``point_cloud_xyz_radial_node``.

The radial components take an unrectified image, where each pixel is the distance from the camera center to the point.
They use the ``K`` and ``D`` matrices of the camera info to find the ray of each pixel, instead of the ``P`` matrix.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth/image_raw** (sensor_msgs/msg/Image): Unrectified radial depth image, ``32FC1`` or ``16UC1``.
* **depth/camera_info** (sensor_msgs/msg/CameraInfo): Camera info, next to ``depth/image_raw``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y`` and ``z``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **queue_size** (int, default: 5): Depth of the subscription queue.

.. _PointCloudXyzrgbRadialNode:

depth_image_proc::PointCloudXyzrgbRadialNode
--------------------------------------------

Combines a radial depth image and a color image into a colored point cloud.
Executable: ``point_cloud_xyzrgb_radial_node``.

As for ``PointCloudXyzrgbNode``, both images must have the same size, and the inputs are synchronized with approximate timestamps by default.
Unlike ``PointCloudXyzrgbNode``, messages are dropped, with a warning, if the depth image and the color image have different frames.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth/image_raw** (sensor_msgs/msg/Image): Unrectified radial depth image, ``32FC1`` or ``16UC1``.
* **rgb/image_raw** (sensor_msgs/msg/Image): Unrectified color image, with the same encodings as ``PointCloudXyzrgbNode``.
* **rgb/camera_info** (sensor_msgs/msg/CameraInfo): Camera info, next to ``rgb/image_raw``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y``, ``z`` and ``rgb``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **image_transport** (string, default: ``raw``): Transport used for the color image.
* **exact_sync** (bool, default: false): Only combine messages with exactly the same timestamp.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.

.. _PointCloudXyziRadialNode:

depth_image_proc::PointCloudXyziRadialNode
------------------------------------------

Combines a radial depth image and an intensity image into a point cloud with intensity.
Executable: ``point_cloud_xyzi_radial_node``.

The three inputs must have exactly the same timestamp.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth/image_raw** (sensor_msgs/msg/Image): Unrectified radial depth image, ``32FC1`` or ``16UC1``.
* **intensity/image_raw** (sensor_msgs/msg/Image): Unrectified intensity image, ``mono8``, ``mono16``, ``16UC1`` or ``32FC1``.
* **intensity/camera_info** (sensor_msgs/msg/CameraInfo): Camera info, next to ``intensity/image_raw``.

Published Topics
^^^^^^^^^^^^^^^^
* **points** (sensor_msgs/msg/PointCloud2): Point cloud with the fields ``x``, ``y``, ``z`` and ``intensity``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **image_transport** (string, default: ``raw``): Transport used for the intensity image.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.

.. _RegisterNode:

depth_image_proc::RegisterNode
------------------------------

Registers a depth image to another camera, usually the color camera of an RGB-D camera: it reprojects each pixel of the depth image into the image of the other camera.
Executable: ``register_node``.
The images below show a depth image before and after registration to the color camera:

|depth_before| |depth_after|

.. |depth_before| image:: images/depth.png
   :width: 49%

.. |depth_after| image:: images/depth_reg.png
   :width: 49%

The registered depth image has the size of the other camera, its frame, and the encoding of the input.
When several depth pixels fall on the same pixel, the closest is kept.
The three inputs are synchronized with approximate timestamps.

The node looks up the transform from the frame of ``depth/camera_info`` to the frame of ``rgb/camera_info`` in tf, at the time of the depth image.
These frames must not start with ``/``, which tf2 rejects.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **depth/image_rect** (sensor_msgs/msg/Image): Rectified depth image, ``32FC1`` or ``16UC1``.
* **depth/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the depth camera.
* **rgb/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the other camera.

The two camera info topics are not derived from the image topic: remap them independently.

Published Topics
^^^^^^^^^^^^^^^^
* **depth_registered/image_rect** (sensor_msgs/msg/Image): Depth image registered to the other camera.
* **depth_registered/camera_info** (sensor_msgs/msg/CameraInfo): Copy of ``rgb/camera_info``, with the timestamp of the registered image.
  It is next to ``depth_registered/image_rect``.

Parameters
^^^^^^^^^^
* **depth_image_transport** (string, default: ``raw``): Transport used for the depth image.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
* **fill_upsampling_holes** (bool, default: false): If the other camera has a higher resolution, fill the holes between the reprojected pixels, by drawing each depth pixel as a small rectangle.
* **use_rgb_timestamp** (bool, default: false): Give the registered image the timestamp of ``rgb/camera_info`` instead of the timestamp of the depth image.

Required tf Transforms
^^^^^^^^^^^^^^^^^^^^^^
* frame of ``depth/camera_info`` → frame of ``rgb/camera_info``: Usually published by the driver of the camera, or by a ``static_transform_publisher``.

.. _ConvertMetricNode:

depth_image_proc::ConvertMetricNode
-----------------------------------

Converts a depth image between millimeters and meters:

* ``16UC1`` in millimeters to ``32FC1`` in meters. Pixels at 0 become ``NaN``.
* ``32FC1`` in meters to ``16UC1`` in millimeters. ``NaN`` pixels become 0.

Executable: ``convert_metric_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image_raw** (sensor_msgs/msg/Image): Depth image, ``16UC1`` or ``32FC1``.

Published Topics
^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Converted depth image.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used for the input image.

.. _DisparityNode:

depth_image_proc::DisparityNode
-------------------------------

Converts a depth image to a disparity image, for nodes that expect the output of a stereo camera, like ``stereo_image_proc``.
For all other uses, prefer depth images.
Executable: ``disparity_node``.

The disparity of a pixel is ``d = f * T / Z``, with ``Z`` its depth, ``f`` the focal length and ``T`` the baseline, the distance between the two cameras of the stereo camera.
Both are taken from the projection matrix ``P`` of ``right/camera_info``: ``f = P[0]`` and ``T = -P[3] / P[0]``.
The camera info of an RGB-D camera usually has no baseline, ``P[3] = 0``, which gives a disparity of 0 everywhere: set it from the actual baseline of the camera.

The images below show a depth image, and the disparity image, colored by ``disparity_view`` from ``image_view``:

|depth_disp| |disparity|

.. |depth_disp| image:: images/depth.png
   :width: 49%

.. |disparity| image:: images/disparity.png
   :width: 49%

The depth image and the camera info must have exactly the same timestamp.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **left/image_rect** (sensor_msgs/msg/Image): Rectified depth image, ``32FC1`` or ``16UC1``.
* **right/camera_info** (sensor_msgs/msg/CameraInfo): Camera info with the baseline in its ``P`` matrix.
  It is not derived from the image topic: remap it independently.

Published Topics
^^^^^^^^^^^^^^^^
* **left/disparity** (stereo_msgs/msg/DisparityImage): Disparity image, ``32FC1``, in pixels. Pixels without depth have a disparity of 0.
  Its ``min_disparity`` and ``max_disparity`` are computed from ``max_range`` and ``min_range``.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used for the depth image.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic.
* **min_range** (double, default: 0.0): Smallest depth measured by the camera, in meters. Sets ``max_disparity = f * T / min_range``.
* **max_range** (double, default: +Inf): Largest depth measured by the camera, in meters. Sets ``min_disparity = f * T / max_range``.
* **delta_d** (double, default: 0.125): Smallest disparity step, in pixels, copied to the ``delta_d`` of the message.

.. _CropForemostNode:

depth_image_proc::CropForemostNode
----------------------------------

Keeps only the closest object of a depth image: it finds the smallest depth of the image, ignoring the pixels at 0, and sets all the pixels farther than this depth plus ``distance`` to 0.
Executable: ``crop_foremost_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image_raw** (sensor_msgs/msg/Image): Depth image, or any other single channel image.

Published Topics
^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Cropped image, with the encoding of the input. ``NaN`` pixels become 0.

Parameters
^^^^^^^^^^
* **distance** (double, default: 0.0): Depth range kept beyond the closest pixel, in the unit of the image: meters for ``32FC1``, millimeters for ``16UC1``. Read only when the node starts.
* **image_transport** (string, default: ``raw``): Transport used for the input image.
