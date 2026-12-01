Tutorials
=========

.. _Using image_proc Launch File:

Debayering and rectifying a camera
----------------------------------

This tutorial uses the ``image_proc.launch.py`` launch file to get color, undistorted images from a camera.

Prerequisites
^^^^^^^^^^^^^

You need a camera driver that publishes ``image_raw`` and ``camera_info``, with a calibrated camera.
To calibrate it, see `camera_calibration <https://docs.ros.org/en/rolling/p/camera_calibration/>`_.
Without a camera, you can simulate one with `image_publisher <https://docs.ros.org/en/rolling/p/image_publisher/>`_ and a calibration file.

.. warning::

   With Fast DDS, the default RMW implementation, ``image_rect`` and ``image_rect_color`` are not published if the camera publishes ``camera_info`` with the ``VOLATILE`` durability.
   See :ref:`known-issues`.

1. Find the camera topics
^^^^^^^^^^^^^^^^^^^^^^^^^

Start your camera driver and list the raw image topics:

.. code-block:: console

   $ ros2 topic list | grep image_raw
   /my_camera/image_raw

In this tutorial the camera publishes ``/my_camera/image_raw`` and ``/my_camera/camera_info``.

2. Start image_proc
^^^^^^^^^^^^^^^^^^^

Start ``image_proc`` in the namespace of the camera.
If you run on a robot, start it on the robot, next to the camera driver, so that raw images do not go over the network:

.. code-block:: console

   $ ros2 launch image_proc image_proc.launch.py namespace:=my_camera

The components subscribe to ``image_raw`` and ``camera_info`` in the ``/my_camera`` namespace, and publish ``image_mono``, ``image_color``, ``image_rect`` and ``image_rect_color`` in the same namespace.

3. View the images
^^^^^^^^^^^^^^^^^^

In another terminal (on your computer, if you run on a robot), display the color, undistorted image:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /my_camera/image_rect_color

The components are lazy: nothing is computed until a node, here ``rqt_image_view``, subscribes to an output.

.. _Launch image_proc Components:

Building a pipeline from components
-----------------------------------

``image_proc.launch.py`` starts a fixed pipeline.
To build your own, load the components you need in a container from your own launch file.

This tutorial reduces the resolution of a camera by 2 with ``CropDecimateNode``, and then rectifies the smaller image with ``RectifyNode``.
Decimating first makes the rectification 4 times cheaper.
``CropDecimateNode`` updates the camera info for the smaller image, so ``RectifyNode`` can still rectify it.

Prerequisites
^^^^^^^^^^^^^

You need a calibrated camera that publishes ``/my_camera/image_raw`` and ``/my_camera/camera_info``, as in the previous tutorial.

If you have not done so already `create a workspace <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html>`_.

1. Create a package
^^^^^^^^^^^^^^^^^^^

In the ``src`` directory of your workspace, create a package for the launch file:

.. code-block:: console

   $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 image_proc_tutorial
   $ mkdir image_proc_tutorial/launch

2. Write the launch file
^^^^^^^^^^^^^^^^^^^^^^^^

Create ``launch/downsized.launch.py``:

.. code-block:: python

   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       return LaunchDescription([
           ComposableNodeContainer(
               name='downsized_container',
               namespace='my_camera',
               package='rclcpp_components',
               executable='component_container',
               composable_node_descriptions=[
                   ComposableNode(
                       package='image_proc',
                       plugin='image_proc::CropDecimateNode',
                       name='decimate',
                       namespace='my_camera',
                       parameters=[{
                           'decimation_x': 2,
                           'decimation_y': 2,
                       }],
                       remappings=[
                           ('in/image_raw', 'image_raw'),
                           ('out/image_raw', 'downsized/image_raw'),
                       ],
                   ),
                   ComposableNode(
                       package='image_proc',
                       plugin='image_proc::RectifyNode',
                       name='rectify',
                       namespace='my_camera',
                       remappings=[
                           ('image', 'downsized/image_raw'),
                           ('image_rect', 'downsized/image_rect'),
                       ],
                   ),
               ],
               output='screen',
           ),
       ])

Both components are loaded in the same container, in the ``my_camera`` namespace:

* ``CropDecimateNode`` subscribes to ``image_raw`` and ``camera_info``, and publishes ``downsized/image_raw`` and ``downsized/camera_info``.
  Remapping ``in/image_raw`` and ``out/image_raw`` is enough: the camera info topics follow the image topics.
* ``RectifyNode`` subscribes to ``downsized/image_raw`` and ``downsized/camera_info``, and publishes ``downsized/image_rect``.

.. note::

   If the camera publishes Bayer images, ``CropDecimateNode`` also debayers them: with an even decimation, the output is a ``bgr8`` image.

3. Install the launch file
^^^^^^^^^^^^^^^^^^^^^^^^^^

Add the dependencies to ``package.xml``:

.. code-block:: xml

   <exec_depend>image_proc</exec_depend>
   <exec_depend>launch_ros</exec_depend>
   <exec_depend>rclcpp_components</exec_depend>

and install the ``launch`` directory in ``CMakeLists.txt``, before ``ament_package()``:

.. code-block:: cmake

   install(DIRECTORY launch
     DESTINATION share/${PROJECT_NAME})

4. Build and run
^^^^^^^^^^^^^^^^

Build the package from the root of your workspace, source it and start the launch file:

.. code-block:: console

   $ colcon build --packages-select image_proc_tutorial
   $ source install/setup.bash
   $ ros2 launch image_proc_tutorial downsized.launch.py

In another terminal, check the size of the rectified image, half the size of the camera image:

.. code-block:: console

   $ ros2 topic echo --once --field width /my_camera/downsized/image_rect

and display it:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /my_camera/downsized/image_rect

Using compressed images
-----------------------

All the components use ``image_transport``.
When the camera is on another computer, for example on a robot connected over WiFi, subscribing to the compressed image instead of the raw one uses much less bandwidth.

The ``image_transport`` parameter selects the transport used to subscribe to the input image.
For example, to rectify the compressed image of a camera (``/my_camera/image_raw/compressed``):

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args \
       -r image:=/my_camera/image_raw \
       -p image_transport:=compressed

The ``compressed`` transport is provided by `image_transport_plugins <https://github.com/ros-perception/image_transport_plugins>`_, which must be installed on both computers.

Remapping camera_info Topics
----------------------------
See `the tutorial in image_pipeline <https://docs.ros.org/en/rolling/p/image_pipeline/tutorials.html#remapping-camera-info-topics>`_.

Using QoS Overrides
-------------------
See `the tutorial in image_pipeline <https://docs.ros.org/en/rolling/p/image_pipeline/tutorials.html#using-qos-overrides>`_.

Tracking an ArUco marker
------------------------

This tutorial generates an ArUco marker, publishes a picture of it with ``image_publisher`` as if it came from a camera, and tracks it with ``TrackMarkerNode``.
Replace ``image_publisher`` with your camera to track a real marker.

Prerequisites
^^^^^^^^^^^^^

You need ``image_publisher`` and the Python bindings of OpenCV with the ``aruco`` module (OpenCV 4.7 or newer):

.. code-block:: console

   $ sudo apt install ros-rolling-image-publisher python3-opencv

1. Generate a marker
^^^^^^^^^^^^^^^^^^^^

``TrackMarkerNode`` looks for one marker of one dictionary.
By default, it looks for the marker ``0`` of the ``DICT_6X6_250`` dictionary: 6x6 markers with IDs from 0 to 249.

Generate a picture of the marker ``7``, 100 pixels wide, in the middle of a 640x480 white image:

.. code-block:: console

   $ python3 -c "
   import cv2, numpy as np
   dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
   image = np.full((480, 640), 255, np.uint8)
   image[190:290, 270:370] = cv2.aruco.generateImageMarker(dictionary, 7, 100)
   cv2.imwrite('marker.png', image)"

To print a marker, generate it larger, for example 1000 pixels wide, and keep a white border around it.
Markers can also be generated online, for example with `this generator <https://chev.me/arucogen/>`_.

2. Publish the picture
^^^^^^^^^^^^^^^^^^^^^^

Publish ``marker.png`` with ``image_publisher``, with a horizontal field of view of 90 degrees.
``image_publisher`` publishes ``image_raw`` and a matching ``camera_info``, with a focal length of 320 pixels:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node marker.png --ros-args -p field_of_view:=90.0

3. Track the marker
^^^^^^^^^^^^^^^^^^^

In another terminal, start ``TrackMarkerNode``.
Set ``marker_id`` to the ID of the marker, and ``marker_size`` to the length of its edge, in meters: here 10 cm.
With a real marker, measure the printed marker, since printing can scale it.

.. code-block:: console

   $ ros2 run image_proc track_marker_node --ros-args \
       -r image:=image_raw \
       -p marker_id:=7 -p marker_size:=0.1

In a third terminal, print the pose of the marker:

.. code-block:: console

   $ ros2 topic echo --once /tracked_pose
   header:
     stamp:
       sec: 1796166361
       nanosec: 72378278
     frame_id: camera
   pose:
     position:
       x: -0.0005050505116062987
       y: -0.0005050505116062846
       z: 0.32323232804574886
     orientation:
       x: 1.0
       y: -7.928488084958457e-21
       z: 3.100639984395459e-11
       w: -3.100624739939141e-11
   ---

The pose is in the frame of the image, the optical frame of the camera: x to the right, y down and z forward.
The marker is in the center of the image, about 0.32 m in front of the camera: a 0.1 m marker that is 100 pixels wide, seen with a focal length of 320 pixels.
Its z axis points towards the camera, hence the 180 degree rotation around x.
