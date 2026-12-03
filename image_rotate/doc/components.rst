Nodes and Components
====================

.. _ImageFlipNode:

image_rotate::ImageFlipNode
---------------------------

Rotates images by a multiple of 90 degrees, counter-clockwise.
Executable: ``image_flip_node``. Default node name: ``ImageFlipNode``.

.. image:: images/image_flip.png

From left to right: the input image, and ``rotation_steps`` 1, 2 and 3.

It publishes the static transform from the camera frame to the rotated frame on ``/tf_static``: a rotation of ``rotation_steps`` times 90 degrees around the z axis.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Image to rotate, in any encoding.
* **camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the image, in the same namespace as ``image``. Only if ``use_camera_info`` is true.

Published Topics
^^^^^^^^^^^^^^^^
* **rotated/image** (sensor_msgs/msg/Image): Rotated image, in the rotated frame.
* **rotated/camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the rotated image, with the new size and frame, but not rotated intrinsics (see :ref:`known-issues`). Only if ``use_camera_info`` is true.
* **/tf_static** (tf2_msgs/msg/TFMessage): Transform from the camera frame to the rotated frame.

Parameters
^^^^^^^^^^
* **rotation_steps** (int, default: 2): Number of 90 degree counter-clockwise rotations:

  * 0: no rotation
  * 1: 90 degrees counter-clockwise
  * 2: 180 degrees
  * 3: 90 degrees clockwise

  Can be changed at runtime.
* **use_camera_info** (bool, default: true): If true, subscribe to ``camera_info`` too, take the camera frame from it, and publish ``rotated/camera_info``. If false, take the camera frame from the image.
* **output_frame_id** (string, default: ""): Frame of the rotated image. Empty means the camera frame with a ``_rotated`` suffix.
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.

.. _ImageRotateNode:

image_rotate::ImageRotateNode
-----------------------------

Rotates images by an angle computed from TF, so that the projection of a source vector onto the image is aligned with the projection of a target vector.
The two vectors can be in any TF frame, so the angle follows the motion of the camera.
The output image is square, and the parts outside of the input image are black.
Executable: ``image_rotate``. Default node name: ``ImageRotateNode``.

.. warning::

   The angle is currently wrong, see :ref:`known-issues`.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): Image to rotate, in any encoding.
* **camera_info** (sensor_msgs/msg/CameraInfo): Camera info of the image, in the same namespace as ``image``, only used for its frame. Only if ``use_camera_info`` is true and ``input_frame_id`` is empty.

Published Topics
^^^^^^^^^^^^^^^^
* **rotated/image** (sensor_msgs/msg/Image): Rotated image, in the rotated frame.
* **/tf** (tf2_msgs/msg/TFMessage): Transform from the camera frame to the rotated frame, with every image.

It does not publish a camera info.

Parameters
^^^^^^^^^^
* **target_frame_id** (string, default: ""): Frame of the target vector. Empty means the camera frame. Set it, for example to ``base_link``, otherwise the image is not rotated (see :ref:`choosing-rotation`).
* **target_x**, **target_y**, **target_z** (double, default: 0.0, 0.0, 1.0): The target vector. Can be changed at runtime.
* **source_frame_id** (string, default: ""): Frame of the source vector. Empty means the camera frame.
* **source_x**, **source_y**, **source_z** (double, default: 0.0, -1.0, 0.0): The source vector: by default the up direction of the image. Can be changed at runtime.
* **input_frame_id** (string, default: ""): Frame of the input image. Empty means the frame of the ``camera_info`` or of the image, depending on ``use_camera_info``.
* **use_camera_info** (bool, default: true): If true, and ``input_frame_id`` is empty, subscribe to ``camera_info`` too and take the camera frame from it. If false, take the camera frame from the image.
* **output_frame_id** (string, default: ""): Frame of the rotated image. Empty means the camera frame with a ``_rotated`` suffix.
* **max_angular_rate** (double, default: 10.0): Maximum rotation speed of the image, in radians per second. ``0.0`` means no limit.
* **output_image_size** (double, default: 2.0): Size of the side of the square output image, from 0.0 to 3.0. It must be a double, for example ``2.0``, not ``2``. The integer values are:

  * 0.0: the largest square without black borders, the shortest side of the input image divided by √2
  * 1.0: the shortest side of the input image
  * 2.0: the longest side of the input image
  * 3.0: the diagonal of the input image, so that no part of the input image is cut

  Values in between are interpolated.
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.
