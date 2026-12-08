Tutorials
=========

.. _first-tutorial:

Converting the images of an RGB-D camera to point clouds
--------------------------------------------------------

This tutorial converts the depth image of a recorded RGB-D camera to a point cloud, and then to a colored point cloud, and shows them in RViz.
It uses the ``freiburg1_xyz`` sequence of the `TUM RGB-D dataset <https://cvg.cit.tum.de/data/datasets/rgbd-dataset>`_: a Kinect moving slowly over an office desk.

Prerequisites
^^^^^^^^^^^^^

Install ``depth_image_proc`` and ``rviz2`` if needed:

.. code-block:: console

   $ sudo apt install ros-rolling-depth-image-proc ros-rolling-rviz2

1. Get the bag
^^^^^^^^^^^^^^

The bag was recorded with ROS 1.
Download it (480 MB), and convert its camera topics to a ROS 2 bag with `rosbags <https://pypi.org/project/rosbags/>`_, installed in a virtual environment:

.. code-block:: console

   $ wget https://cvg.cit.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_xyz.bag
   $ python3 -m venv ~/rosbags_venv
   $ ~/rosbags_venv/bin/pip install rosbags
   $ ~/rosbags_venv/bin/rosbags-convert --src rgbd_dataset_freiburg1_xyz.bag --dst rgbd_dataset_freiburg1_xyz \
       --include-topic /camera/depth/image /camera/depth/camera_info /camera/rgb/image_color /camera/rgb/camera_info

The converted bag takes about 1.7 GB, as its images are not compressed.
Check its topics:

.. code-block:: console

   $ ros2 bag info rgbd_dataset_freiburg1_xyz
   ...
   Duration:          26.594238245s
   ...
   Topic information: Topic: /camera/depth/camera_info | Type: sensor_msgs/msg/CameraInfo | Count: 798 | Serialization Format: cdr
                      Topic: /camera/depth/image | Type: sensor_msgs/msg/Image | Count: 798 | Serialization Format: cdr
                      Topic: /camera/rgb/camera_info | Type: sensor_msgs/msg/CameraInfo | Count: 798 | Serialization Format: cdr
                      Topic: /camera/rgb/image_color | Type: sensor_msgs/msg/Image | Count: 798 | Serialization Format: cdr

The camera publishes at 30 Hz:

* ``/camera/rgb/image_color``, the color image, in ``rgb8``,
* ``/camera/depth/image``, the depth image, in ``32FC1``: the depth in meters, ``NaN`` where the Kinect has no measurement.

|rgb| |depth|

.. |rgb| image:: images/tum_rgb.jpg
   :width: 49%

.. |depth| image:: images/tum_depth.png
   :width: 49%

On the right, the depth image is shown from blue, close, to red, far, and in black where there is no measurement.

The depth image is already registered to the color camera: it has the frame of the color camera, ``/openni_rgb_optical_frame``, and its pixels match the pixels of the color image.
The black borders on its top and right are the parts of the color image that the depth camera does not see.

2. Compute the point cloud
^^^^^^^^^^^^^^^^^^^^^^^^^^

Run ``point_cloud_xyz_node`` on the depth image:

.. code-block:: console

   $ ros2 run depth_image_proc point_cloud_xyz_node --ros-args \
       -r image_rect:=/camera/depth/image -r points:=/camera/depth/points

The node finds the camera info next to the image, on ``/camera/depth/camera_info``.

3. Play the bag
^^^^^^^^^^^^^^^

In another terminal, play the bag in a loop:

.. code-block:: console

   $ ros2 bag play --loop rgbd_dataset_freiburg1_xyz

4. Show the point cloud
^^^^^^^^^^^^^^^^^^^^^^^

In a third terminal, run ``rviz2``:

* set the **Fixed Frame** to ``/openni_rgb_optical_frame``, the frame of the depth image,
* add a **PointCloud2** display on ``/camera/depth/points``,
* set its **Color Transformer** to ``AxisColor``, to color the points by their z coordinate, their depth.

.. image:: images/tum_points_xyz.png
   :alt: the point cloud in RViz, colored by depth
   :width: 60%

The desk, close to the camera, is red, and the walls are blue.

The bag has no tf data, so RViz shows the warning ``Fixed Frame: No tf data`` in **Global Status**.
It can be ignored: the point cloud is already in the fixed frame.

You can also check that the point cloud is published with ``ros2 topic hz /camera/depth/points``.
It should be published at the rate of the camera, 30 Hz, but see the note below.

.. note::

   A 640x480 point cloud is 5 MB, and 10 MB with colors.
   With Fast DDS, the default middleware, a subscriber in another process, like RViz or ``ros2 topic hz``, may receive only a few point clouds per second.
   If so, run ``export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`` in every terminal of this tutorial.

5. Color the point cloud
^^^^^^^^^^^^^^^^^^^^^^^^

As the depth image is registered to the color camera, ``point_cloud_xyzrgb_node`` can combine it with the color image.
In a new terminal:

.. code-block:: console

   $ ros2 run depth_image_proc point_cloud_xyzrgb_node --ros-args \
       -r rgb/image_rect_color:=/camera/rgb/image_color \
       -r depth_registered/image_rect:=/camera/depth/image \
       -r points:=/camera/depth_registered/points

In RViz, change the topic of the **PointCloud2** display to ``/camera/depth_registered/points``, and its **Color Transformer** to ``RGB8``:

.. image:: images/tum_points_xyzrgb.png
   :alt: the colored point cloud in RViz
   :width: 60%

The depth image and the color image of the Kinect are not taken at the same time: the depth image is about 8 milliseconds older.
That is why ``point_cloud_xyzrgb_node`` synchronizes its inputs with approximate timestamps by default.
With ``-p exact_sync:=true``, it would publish nothing.

When the bag restarts, the timestamps go back in time: the node logs ``Messages of type ... arrived out of order`` the first time, and stops publishing for a few seconds.

.. _composition:

Running the components in one container
---------------------------------------

Each node of the first tutorial runs in its own process, and every depth image is copied to both of them.
To avoid these copies, load the components in a single container, with a launch file.
Save this as ``point_clouds.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       container = ComposableNodeContainer(
           name='depth_image_proc_container',
           namespace='',
           package='rclcpp_components',
           executable='component_container',
           composable_node_descriptions=[
               ComposableNode(
                   package='depth_image_proc',
                   plugin='depth_image_proc::PointCloudXyzNode',
                   name='point_cloud_xyz_node',
                   remappings=[
                       ('image_rect', '/camera/depth/image'),
                       ('points', '/camera/depth/points'),
                   ],
               ),
               ComposableNode(
                   package='depth_image_proc',
                   plugin='depth_image_proc::PointCloudXyzrgbNode',
                   name='point_cloud_xyzrgb_node',
                   remappings=[
                       ('rgb/image_rect_color', '/camera/rgb/image_color'),
                       ('depth_registered/image_rect', '/camera/depth/image'),
                       ('points', '/camera/depth_registered/points'),
                   ],
               ),
           ],
           output='screen',
       )
       return LaunchDescription([container])

Stop the two nodes of the first tutorial, and run:

.. code-block:: console

   $ ros2 launch ./point_clouds.launch.py

It publishes the same two point clouds, from the nodes ``/point_cloud_xyz_node`` and ``/point_cloud_xyzrgb_node``.

Converting a depth image to millimeters
---------------------------------------

``convert_metric_node`` converts a ``32FC1`` depth image in meters to a ``16UC1`` image in millimeters, and back.
With the bag of the first tutorial:

.. code-block:: console

   $ ros2 run depth_image_proc convert_metric_node --ros-args \
       -r image_raw:=/camera/depth/image -r image:=/camera/depth_mm/image

``/camera/depth_mm/image`` is a ``16UC1`` image, with 0 where the input is ``NaN``.

``convert_metric_node`` does not publish a camera info.
To compute a point cloud from the converted image, remap the camera info that the node expects, ``/camera/depth_mm/camera_info``, to the camera info of the depth camera:

.. code-block:: console

   $ ros2 run depth_image_proc point_cloud_xyz_node --ros-args \
       -r image_rect:=/camera/depth_mm/image \
       -r /camera/depth_mm/camera_info:=/camera/depth/camera_info \
       -r points:=/camera/depth_mm/points

This works because ``convert_metric_node`` keeps the timestamp of the input, so the image and the camera info still have the same timestamp.

Using compressed images
-----------------------

All the components subscribe to their images with ``image_transport``, so they can use compressed images, for example over WiFi.
The depth image and the color or intensity image have separate parameters:

* ``depth_image_transport`` for the depth image, for example ``compressedDepth``, from the ``compressed_depth_image_transport`` package,
* ``image_transport`` for the color or intensity image, for example ``compressed``, from the ``compressed_image_transport`` package.

With a transport other than ``raw``, the node subscribes to the topic of the transport, next to the image topic: ``image_rect/compressedDepth`` instead of ``image_rect``.
The camera info is still next to the image topic.

To try it with the bag of the first tutorial, publish a compressed copy of the depth image with ``republish``, as a camera driver would, on ``/camera/depth/image_c/compressedDepth``:

.. code-block:: console

   $ ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressedDepth \
       -r in:=/camera/depth/image -r out:=/camera/depth/image_c

and compute the point cloud from it:

.. code-block:: console

   $ ros2 run depth_image_proc point_cloud_xyz_node --ros-args -p depth_image_transport:=compressedDepth \
       -r image_rect:=/camera/depth/image_c -r points:=/camera/depth/points

The camera info is ``/camera/depth/camera_info``, next to ``/camera/depth/image_c``, so it needs no remapping.
Each compressed depth image is about 110 KB, instead of 1.2 MB.

``ConvertMetricNode``, ``CropForemostNode`` and ``DisparityNode`` only have an ``image_transport`` parameter, used for their depth image.

Remapping camera_info topics
----------------------------

See `Remapping camera_info Topics <https://docs.ros.org/en/rolling/p/image_pipeline/tutorials.html#remapping-camera-info-topics>`_ in the ``image_pipeline`` documentation.

Using QoS overrides
-------------------

See `Using QoS Overrides <https://docs.ros.org/en/rolling/p/image_pipeline/tutorials.html#using-qos-overrides>`_ in the ``image_pipeline`` documentation.
