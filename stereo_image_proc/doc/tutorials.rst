Tutorials
=========

.. _first-tutorial:

Processing the images of a stereo camera
----------------------------------------

This tutorial computes the disparity image and the point cloud of a recorded stereo camera, and shows them.
It uses a bag recorded with the narrow stereo camera of a PR2 robot: a detergent bottle on a rotating pan-tilt table, in front of a wall.
A projector adds a texture to the scene, which helps the stereo matching on blank surfaces like the wall and the table.

Prerequisites
^^^^^^^^^^^^^

Install ``stereo_image_proc``, ``image_view`` and ``rviz2`` if needed:

.. code-block:: console

   $ sudo apt install ros-rolling-stereo-image-proc ros-rolling-image-view ros-rolling-rviz2

1. Get the bag
^^^^^^^^^^^^^^

The bag was recorded with ROS 1.
Download it, and convert it to a ROS 2 bag with `rosbags <https://pypi.org/project/rosbags/>`_, installed in a virtual environment:

.. code-block:: console

   $ wget http://download.ros.org/data/stereo_image_proc/rotating_detergent_1_6.bag
   $ python3 -m venv ~/rosbags_venv
   $ ~/rosbags_venv/bin/pip install rosbags
   $ ~/rosbags_venv/bin/rosbags-convert --src rotating_detergent_1_6.bag --dst rotating_detergent_1_6

Check its topics:

.. code-block:: console

   $ ros2 bag info rotating_detergent_1_6
   ...
   Duration:          29.721329000s
   ...
   Topic information: Topic: /narrow_stereo_textured/left/camera_info | Type: sensor_msgs/msg/CameraInfo | Count: 437 | Serialization Format: cdr
                      Topic: /narrow_stereo_textured/left/image_raw | Type: sensor_msgs/msg/Image | Count: 437 | Serialization Format: cdr
                      Topic: /narrow_stereo_textured/right/camera_info | Type: sensor_msgs/msg/CameraInfo | Count: 437 | Serialization Format: cdr
                      Topic: /narrow_stereo_textured/right/image_raw | Type: sensor_msgs/msg/Image | Count: 437 | Serialization Format: cdr

The stereo camera is in the ``narrow_stereo_textured`` namespace, with a ``left`` and a ``right`` camera.
The images are ``mono8``.

You can also look at the images with ``rqt_bag rotating_detergent_1_6``:

.. image:: images/rqt_bag_stereo.png
   :alt: rqt_bag showing the topics of the bag

2. Start the stereo pipeline
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Launch ``stereo_image_proc`` in the namespace of the camera:

.. code-block:: console

   $ ros2 launch stereo_image_proc stereo_image_proc.launch.py namespace:=narrow_stereo_textured

.. note::

   With Fast DDS, the default middleware, nothing is published until `#1232 <https://github.com/ros-perception/image_pipeline/pull/1232>`_ is released, see :ref:`known-issues`.
   Until then, run ``export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`` in every terminal of this tutorial.

3. Play the bag
^^^^^^^^^^^^^^^

In another terminal, play the bag in a loop:

.. code-block:: console

   $ ros2 bag play --loop rotating_detergent_1_6

4. Show the disparity image
^^^^^^^^^^^^^^^^^^^^^^^^^^^

In a third terminal, run ``stereo_view``.
It shows the left and right rectified images, and the disparity image:

.. code-block:: console

   $ ros2 run image_view stereo_view --ros-args \
       -r stereo:=narrow_stereo_textured -r image:=image_rect_color

.. image:: images/speckles.png
   :alt: disparity image with the default parameters
   :width: 60%

The colors show the disparity, scaled to the range searched by the matcher: from dark red for the smallest disparity, the farthest points, through blue, cyan, green and yellow, to red for the largest disparity, the closest points.
Gray pixels have no disparity: the matching failed, or the point is not seen by both cameras.

With the default parameters, the wall is found, but the table and the bottle are not: they are too close to the camera.
:doc:`choosing_good_stereo_params` continues from here, and tunes the parameters to see them.

5. Show the point cloud
^^^^^^^^^^^^^^^^^^^^^^^

Check that the point cloud is published, at the rate of the camera, about 15 Hz:

.. code-block:: console

   $ ros2 topic hz /narrow_stereo_textured/points2
   average rate: 14.670
   ...

To see it, run ``rviz2``, set the **Fixed Frame** to ``narrow_stereo_optical_frame``, the frame of the left camera, and add a **PointCloud2** display on ``/narrow_stereo_textured/points2``.

Using compressed images
-----------------------

Both components subscribe to their images with ``image_transport``, so they can use compressed images, for example over WiFi.
Set the ``image_transport`` parameter to the transport to use:

.. code-block:: console

   $ ros2 run stereo_image_proc disparity_node --ros-args -p image_transport:=compressed

The transport must be installed, for example with ``sudo apt install ros-rolling-compressed-image-transport``.

Remapping the camera_info topics
--------------------------------

The components find each camera info next to its image: if ``left/image_rect`` is remapped to ``/my/left/image``, the left camera info is ``/my/left/camera_info``.

.. code-block:: console

   $ ros2 run stereo_image_proc disparity_node --ros-args \
       -r left/image_rect:=/my/left/image -r right/image_rect:=/my/right/image

subscribes to ``/my/left/image``, ``/my/left/camera_info``, ``/my/right/image`` and ``/my/right/camera_info``.

If the camera info is somewhere else, set ``use_image_transport_camera_info`` to false on ``DisparityNode``, and remap ``left/camera_info`` and ``right/camera_info``:

.. code-block:: console

   $ ros2 run stereo_image_proc disparity_node --ros-args \
       -r left/image_rect:=/my/left/image -r right/image_rect:=/my/right/image \
       -p use_image_transport_camera_info:=false \
       -r left/camera_info:=/other/left/camera_info -r right/camera_info:=/other/right/camera_info

``PointCloudNode`` always takes the left camera info next to ``left/image_rect_color``, and subscribes to ``right/camera_info``, which can be remapped.
