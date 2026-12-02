Tutorials
=========

Rotating the image of an upside-down camera
-------------------------------------------

A camera mounted upside down gives upside-down images.
This tutorial rotates them by 180 degrees with ``image_flip_node``.
It uses `image_publisher <https://docs.ros.org/en/rolling/p/image_publisher/>`_ to stand in for the camera, so it can be done without a camera.

Prerequisites
^^^^^^^^^^^^^

Install ``image_publisher`` and ``rqt_image_view`` if needed:

.. code-block:: console

   $ sudo apt install ros-rolling-image-publisher ros-rolling-rqt-image-view

1. Start the camera
^^^^^^^^^^^^^^^^^^^

Publish a picture on ``/camera/image_raw`` and ``/camera/camera_info``, in the ``camera`` frame:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node \
       $(ros2 pkg prefix --share image_publisher)/launch/splash.png \
       --ros-args -r __ns:=/camera

With your own camera, use its topics instead.
If it does not publish ``camera_info``, add ``-p use_camera_info:=false`` to the next command.

2. Rotate the image
^^^^^^^^^^^^^^^^^^^

In another terminal, rotate the image by 2 steps of 90 degrees:

.. code-block:: console

   $ ros2 run image_rotate image_flip_node --ros-args \
       -r image:=/camera/image_raw \
       -r rotated/image:=/camera_rotated/image \
       -p rotation_steps:=2

``image_flip_node`` publishes ``/camera_rotated/image`` and ``/camera_rotated/camera_info``.

.. note::

   Remap ``rotated/image`` to another namespace than the camera.
   The camera info is published next to the image: ``/camera/image_rotated`` would publish a second ``/camera/camera_info``, mixed with the one of the camera.

3. View the result
^^^^^^^^^^^^^^^^^^

In a third terminal, show the rotated image:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /camera_rotated/image

``image_flip_node`` only processes images while something subscribes to the rotated image.

4. Check the frames
^^^^^^^^^^^^^^^^^^^

The rotated image is in the ``camera_rotated`` frame.
Check the transform that ``image_flip_node`` published from ``camera``:

.. code-block:: console

   $ ros2 run tf2_ros tf2_echo camera camera_rotated
   At time 0.0
   - Translation: [0.000, 0.000, 0.000]
   - Rotation: in Quaternion (xyzw) [0.000, 0.000, 1.000, 0.000]
   ...

It is a rotation of 180 degrees around the z axis, the optical axis of the camera.

5. Change the rotation
^^^^^^^^^^^^^^^^^^^^^^

``rotation_steps`` can be changed while the node runs.
For a camera mounted on its side, rotate by 90 degrees clockwise:

.. code-block:: console

   $ ros2 param set /ImageFlipNode rotation_steps 3

The image in ``rqt_image_view`` and the ``camera_rotated`` frame are updated.
