Nodes and Components
====================

``image_proc`` provides the components below.
Each one is also available as an executable that runs it alone, for example:

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args -r image:=/my_camera/image_raw -r camera_info:=/my_camera/camera_info

Loading the components in the same container, for example with ``image_proc.launch.py`` or as in :ref:`Launch image_proc Components`, avoids copying the images between them.

All the components:

* subscribe to their input only when something subscribes to one of their outputs (see :ref:`lazy-subscriptions`),
* have an ``image_transport`` parameter (string, default: ``raw``), the transport used to subscribe to the input image, for example ``compressed``,
* accept QoS overrides for their image output, for example ``qos_overrides./image_rect.publisher.reliability``,
* read their parameters only at startup.

.. _DebayerNode:

image_proc::DebayerNode
-----------------------

Converts a raw image to a monochrome and a color image.
Executable: ``debayer_node``. Default node name: ``DebayerNode``.

It handles these encodings:

* Bayer, 8 or 16 bits: debayered with the ``debayer`` algorithm to ``bgr8`` or ``bgr16`` for ``image_color``, and converted to ``mono8`` or ``mono16`` for ``image_mono``.
* ``yuv422`` and ``yuv422_yuy2``: converted to ``bgr8``.
* Color (``bgr8``, ``rgb8``, ...): published unchanged on ``image_color``, and converted for ``image_mono``.
* Monochrome: published unchanged on both topics, with a warning for each image published on ``image_color``.

Other encodings, including ``8UC3``, which does not tell the order of the channels, are rejected with a warning.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image_raw** (sensor_msgs/msg/Image): Raw image from the camera driver.

Published Topics
^^^^^^^^^^^^^^^^
* **image_mono** (sensor_msgs/msg/Image): Monochrome image.
* **image_color** (sensor_msgs/msg/Image): Color image.

Parameters
^^^^^^^^^^
* **debayer** (int, default: 3): Debayering algorithm. Possible values are:

  * Bilinear (0): Fast algorithm using bilinear interpolation.
  * EdgeAware (1): Edge-aware algorithm. Only for ``bayer_grbg8``; other encodings fall back to Bilinear, with a warning.
  * EdgeAwareWeighted (2): Weighted edge-aware algorithm. Only for ``bayer_grbg8``; other encodings fall back to Bilinear, with a warning.
  * VNG (3): Slow but high quality Variable Number of Gradients algorithm.

.. _RectifyNode:

image_proc::RectifyNode
-----------------------

Removes the lens distortion of an image, using the calibration in the camera info.
Executable: ``rectify_node``. Default node name: ``RectifyNode``.

* If the camera info is not calibrated (``k[0]`` is ``0``), it logs an error and publishes nothing.
* If the camera info has no distortion (``d`` is empty or all zeros), it publishes the input image unchanged.

Run one ``RectifyNode`` for each image to rectify, for example one for ``image_mono`` and one for ``image_color``, with ``image`` remapped.
The image and the camera info must have the same timestamp.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Unrectified image, in any encoding.
* **camera_info** (sensor_msgs/msg/CameraInfo): Camera calibration. Taken from the same namespace as ``image``: if ``image`` is remapped to ``/my_camera/image_mono``, it subscribes to ``/my_camera/camera_info``.

Published Topics
^^^^^^^^^^^^^^^^
* **image_rect** (sensor_msgs/msg/Image): Rectified image, with the same encoding and header as the input image.

Parameters
^^^^^^^^^^
* **interpolation** (int, default: 1): Interpolation between source image pixels. Possible values are:

  * NN (0): Nearest neighbor
  * Linear (1): Bilinear
  * Cubic (2): Bicubic
  * Lanczos4 (4): Lanczos over 8x8 neighborhood

* **queue_size** (int, default: 5): Not used.

.. _ResizeNode:

image_proc::ResizeNode
----------------------

Resizes an image, and scales its camera info to match: the focal lengths, the optical center and the region of interest.
Executable: ``resize_node``. Default node name: ``ResizeNode``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image/image_raw** (sensor_msgs/msg/Image): Image to resize, in any encoding.
* **image/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the image.

Published Topics
^^^^^^^^^^^^^^^^
* **resize/image_raw** (sensor_msgs/msg/Image): Resized image.
* **resize/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the resized image.

Parameters
^^^^^^^^^^
* **use_scale** (bool, default: true): If true, resize by ``scale_width`` and ``scale_height``; if false, resize to ``width`` and ``height``.
* **scale_width** (double, default: 1.0): Horizontal scale factor, if ``use_scale`` is true.
* **scale_height** (double, default: 1.0): Vertical scale factor, if ``use_scale`` is true.
* **width** (int, default: -1): Width of the resized image in pixels, if ``use_scale`` is false. ``-1`` keeps the input width.
* **height** (int, default: -1): Height of the resized image in pixels, if ``use_scale`` is false. ``-1`` keeps the input height.
* **interpolation** (int, default: 1): Interpolation algorithm. Possible values are:

  * NN (0): Nearest-neighbor sampling
  * Linear (1): Bilinear interpolation
  * Cubic (2): Bicubic interpolation over 4x4 neighborhood
  * Area (3): Resampling using pixel area relation, best to shrink an image
  * Lanczos4 (4): Lanczos interpolation over 8x8 neighborhood

.. warning::

   With ``use_scale:=false``, set both ``width`` and ``height``: if one of them is ``-1``, the camera info is wrong (see :ref:`known-issues`).

.. _CropDecimateNode:

image_proc::CropDecimateNode
----------------------------

Crops a region of interest (ROI) of a raw image and decimates it (software binning), and updates the ``binning_x``, ``binning_y`` and ``roi`` fields of the camera info to match, so that the cropped image can still be rectified.
Executable: ``crop_decimate_node``. Default node name: ``CropNonZeroNode`` (see :ref:`known-issues`).

For a Bayer image:

* the offsets and the size of the ROI are rounded down to even numbers, to keep the Bayer pattern,
* the decimation must be even, and the output is a ``bgr8`` or ``bgr16`` image: each 2x2 Bayer block becomes one color pixel.

Without decimation and without ROI, the input is published unchanged.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **in/image_raw** (sensor_msgs/msg/Image): Raw image.
* **in/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the image.

Published Topics
^^^^^^^^^^^^^^^^
* **out/image_raw** (sensor_msgs/msg/Image): Cropped and decimated image.
* **out/camera_info** (sensor_msgs/msg/CameraInfo): Camera info, with binning and ROI fields adjusted to match the output image.

Parameters
^^^^^^^^^^
* **decimation_x** (int, default: 1): Number of pixels to decimate to one horizontally.
* **decimation_y** (int, default: 1): Number of pixels to decimate to one vertically.
* **offset_x** (int, default: 0): X offset of the ROI, in pixels.
* **offset_y** (int, default: 0): Y offset of the ROI, in pixels.
* **width** (int, default: 0): Width of the ROI. ``0`` means up to the right border of the image.
* **height** (int, default: 0): Height of the ROI. ``0`` means up to the bottom border of the image.
* **interpolation** (int, default: 0): Sampling algorithm used to decimate. Possible values are:

  * NN (0): Nearest-neighbor sampling
  * Linear (1): Bilinear interpolation
  * Cubic (2): Bicubic interpolation over 4x4 neighborhood
  * Area (3): Resampling using pixel area relation
  * Lanczos4 (4): Lanczos interpolation over 8x8 neighborhood

* **target_frame_id** (string, default: ""): If set, replaces the ``frame_id`` of the output image and camera info.
* **queue_size** (int, default: 5): Not used.

.. _CropNonZeroNode:

image_proc::CropNonZeroNode
---------------------------

Crops a single-channel image, for example a depth image, to the bounding box of its largest non-zero region.
Images with more than one channel are rejected with an error.
Executable: ``crop_non_zero_node``. Default node name: ``CropNonZeroNode``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image_raw** (sensor_msgs/msg/Image): Single-channel image, for example ``mono8``, ``16UC1`` or ``32FC1``.

Published Topics
^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Cropped image, with the same encoding and header as the input image.

.. _TrackMarkerNode:

image_proc::TrackMarkerNode
---------------------------

Detects an `ArUco marker <https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html>`_ in an image and publishes its pose.
Executable: ``track_marker_node``. Default node name: ``TrackMarkerNode``.

The pose is the position of the center of the marker and its orientation, in the frame of the image header (the optical frame of the camera: x to the right, y down, z forward).
Nothing is published for images in which the marker is not found.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Image in which to look for the marker.
* **camera_info** (sensor_msgs/msg/CameraInfo): Camera calibration, used to compute the pose.

Published Topics
^^^^^^^^^^^^^^^^
* **tracked_pose** (geometry_msgs/msg/PoseStamped): Pose of the marker.

Parameters
^^^^^^^^^^
* **marker_id** (int, default: 0): The ID of the marker to track.
* **marker_size** (double, default: 0.05): Size of the marker edge, in meters.
* **dictionary** (int, default: 10): Marker dictionary, as a value of the ``cv::aruco::PredefinedDictionaryType`` enum.
  The default, 10, is ``DICT_6X6_250``: 6x6 markers with IDs 0 to 249.
