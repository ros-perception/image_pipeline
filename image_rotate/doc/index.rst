image_rotate
============

``image_rotate`` rotates images, to show them in a more natural orientation than the one of the camera.
It provides two nodes:

* ``image_flip_node`` rotates images by a fixed multiple of 90 degrees, for example for a camera mounted upside down or sideways.
* ``image_rotate`` rotates images by any angle, computed from TF, so that a chosen direction, for example the up direction of the robot, always points up in the image.
  It was made to show the images of the PR2 forearm cameras with a consistent up direction while the forearms rotate.

|image_rotate|

.. |image_rotate| image:: images/image_rotate.jpg

The rotated images are meant to be looked at.
Do not use them for further computation: ``image_rotate`` interpolates the image and adds black borders, and neither node publishes a correct camera info for the rotated image.

.. code-block:: console

   $ ros2 run image_rotate image_flip_node --ros-args -r image:=/camera/image_raw -p rotation_steps:=2

See :doc:`components` for the topics and parameters of each node, and :doc:`tutorials` to get started.

.. toctree::
   :maxdepth: 2

   self
   components
   tutorials
   references
   Package information </standards>

1. Nodes
--------

Both nodes are executables, and components that can be loaded in a container.

.. list-table::
   :header-rows: 1
   :widths: 20 32 48

   * - Executable
     - Component
     - Description
   * - ``image_flip_node``
     - :ref:`image_rotate::ImageFlipNode <ImageFlipNode>`
     - Rotates images by 0, 90, 180 or 270 degrees.
   * - ``image_rotate``
     - :ref:`image_rotate::ImageRotateNode <ImageRotateNode>`
     - Rotates images by an angle computed from TF. Currently broken, see :ref:`known-issues`.

Both nodes subscribe to ``image`` and publish ``rotated/image``.
Remap them to the topics you want, for example ``-r image:=/camera/image_raw -r rotated/image:=/camera/image_rotated``.

Both nodes are lazy: they only subscribe to ``image`` when something subscribes to ``rotated/image``.

2. Frames
---------

The rotated image is in a new frame, rotated around the optical axis (z) of the camera frame.
By default its name is the name of the camera frame with a ``_rotated`` suffix, for example ``camera_rotated``; the ``output_frame_id`` parameter changes it.
Both nodes publish the transform from the camera frame to the rotated frame, so the rotated image can be placed correctly, for example in RViz:

* ``image_flip_node`` publishes it once, on ``/tf_static``, and again when ``rotation_steps`` changes.
* ``image_rotate`` publishes it on ``/tf`` with every image, since the angle changes.

The camera frame is taken from the ``camera_info`` message, or from the image when ``use_camera_info`` is false.

.. note::

   With ``use_camera_info`` true, the default, the nodes wait for both an image and a ``camera_info`` message with the same timestamp, and do nothing if the camera does not publish ``camera_info``.
   Set ``use_camera_info:=false`` for a camera without ``camera_info``.

.. _choosing-rotation:

3. Choosing the rotation of image_rotate
----------------------------------------

``image_rotate`` uses two vectors:

* the **source** vector, a direction in the image that should point towards the target.
  By default ``(0, -1, 0)`` in the camera frame: the up direction of the image.
* the **target** vector, the direction it should point to.
  By default ``(0, 0, 1)`` in ``target_frame_id``.

Both are projected onto the image plane, and the image is rotated by the angle between the two projections.

The default ``target_frame_id`` is empty, which means the camera frame, so the target is the optical axis of the camera.
Its projection is a point, and the image is **not rotated**.
To keep the up direction of the robot at the top of the image, set ``target_frame_id`` to a frame whose z axis points up, for example ``base_link``:

.. code-block:: console

   $ ros2 run image_rotate image_rotate --ros-args \
       -r image:=/camera/image_raw -p target_frame_id:=base_link

If the target is parallel to the optical axis, for example a camera looking straight down with ``target_frame_id:=base_link``, its projection is a point and the image keeps its last angle.

The rotation is smoothed by ``max_angular_rate``, at most 10 radians per second by default.

4. Changing parameters at runtime
---------------------------------

* ``image_flip_node``: ``rotation_steps`` can be changed at runtime.
* ``image_rotate``: ``target_x``, ``target_y``, ``target_z``, ``source_x``, ``source_y`` and ``source_z`` can be changed at runtime.

The other parameters are read only when the node starts: ``ros2 param set`` accepts a new value, but it has no effect.

.. _known-issues:

5. Known issues
---------------

* **image_rotate rotates by a wrong angle.**
  It transforms the target and source vectors with the inverse of the transform between their frame and the camera frame.
  For example, with a camera looking forward and ``target_frame_id:=base_link``, the image is always rotated by 90 degrees, whatever the roll of the camera.
* **The camera info of image_flip_node is not rotated.**
  With ``use_camera_info`` true, ``image_flip_node`` publishes ``rotated/camera_info`` with the width and height of the rotated image, but with the intrinsics (``k``, ``p``) and the distortion of the original image.
  For 90 and 270 degrees, the focal lengths and the principal point are not swapped.
  Do not use it for geometry.
* **image_flip.launch.py does not start**: it runs the ``image_flip`` executable, which is called ``image_flip_node``.
* **output_image_size must be between 0 and 3.**
  Other values are not checked and read outside of an array.
