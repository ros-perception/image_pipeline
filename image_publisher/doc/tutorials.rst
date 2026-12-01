Tutorials
=========

.. _Publishing an image file:

Publishing an image file
------------------------

This tutorial publishes a picture as a camera stream, looks at it and changes the parameters of the node while it runs.
It uses the ``splash.png`` image installed by ``image_publisher``, but any image file works.

Start the node, with a horizontal field of view of 60 degrees:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node \
       $(ros2 pkg prefix image_publisher)/share/image_publisher/launch/splash.png \
       --ros-args -p field_of_view:=60.0

In another terminal, look at the image with ``rqt_image_view``:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /image_raw

The image is 400 x 260 pixels, so the generated camera info has its optical center at (200, 130) and a focal length of :math:`200 / \tan(30°) \approx 346.4` pixels:

.. code-block:: console

   $ ros2 topic echo --once /camera_info --field k
   [346.41016151   0.         200.           0.         346.41016151
    130.           0.           0.           1.        ]
   ---

Now change some parameters while the node is running.
The image in ``rqt_image_view`` is mirrored, and then published at 1 Hz:

.. code-block:: console

   $ ros2 param set /ImagePublisher flip_horizontal true
   Set parameter successful
   $ ros2 param set /ImagePublisher publish_rate 1.0
   Set parameter successful
   $ ros2 topic hz /image_raw
   average rate: 1.000

``image_publisher`` also installs a few launch files that can be used as examples:

* ``image_publisher_file.launch.py`` publishes ``splash.png`` on ``/camera/image_raw`` and ``/camera/camera_info``.
* ``image_publisher_component_file.launch.py`` does the same with the component, loaded in a component container.
* ``image_publisher_mono.launch.py`` publishes the camera device ``0`` on ``/camera/image_raw``.
* ``image_publisher_stereo.launch.py`` publishes the camera devices ``0`` and ``1`` on ``/left/image_raw`` and ``/right/image_raw``.

.. _Testing an image pipeline without a camera:

Testing an image pipeline without a camera
------------------------------------------

This tutorial simulates a calibrated camera with ``image_publisher`` and feeds it to the rectification component of `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_.
The same approach can be used to test any node that processes images, with a picture or a video recorded with the real camera and its real calibration.

Prerequisites
^^^^^^^^^^^^^

This tutorial assumes you have a working knowledge of ROS 2 and that ``image_proc`` and ``rqt_image_view`` are installed.

If you have not done so already `create a workspace <https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html>`_.

1. Create a package
^^^^^^^^^^^^^^^^^^^

In the ``src`` directory of your workspace, create a package for the calibration and the launch file:

.. code-block:: console

   $ ros2 pkg create --build-type ament_cmake --license Apache-2.0 image_publisher_tutorial
   $ mkdir image_publisher_tutorial/config image_publisher_tutorial/launch

2. Add the calibration
^^^^^^^^^^^^^^^^^^^^^^

Create ``config/camera.yaml``, a calibration in the format of ``camera_calibration``, with a strong radial distortion so that the effect of the rectification is visible:

.. code-block:: yaml

   image_width: 400
   image_height: 260
   camera_name: camera
   camera_matrix:
     rows: 3
     cols: 3
     data: [300.0, 0.0, 200.0, 0.0, 300.0, 130.0, 0.0, 0.0, 1.0]
   distortion_model: plumb_bob
   distortion_coefficients:
     rows: 1
     cols: 5
     data: [-0.4, 0.15, 0.0, 0.0, 0.0]
   rectification_matrix:
     rows: 3
     cols: 3
     data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
   projection_matrix:
     rows: 3
     cols: 4
     data: [300.0, 0.0, 200.0, 0.0, 0.0, 300.0, 130.0, 0.0, 0.0, 0.0, 1.0, 0.0]

With your own camera, use the calibration file written by ``camera_calibration`` instead.

3. Write the launch file
^^^^^^^^^^^^^^^^^^^^^^^^

Create ``launch/pipeline.launch.py``:

.. code-block:: python

   import os

   from ament_index_python.packages import get_package_share_directory
   from launch import LaunchDescription
   from launch_ros.actions import ComposableNodeContainer
   from launch_ros.descriptions import ComposableNode


   def generate_launch_description():
       image = os.path.join(
           get_package_share_directory('image_publisher'), 'launch', 'splash.png')

       return LaunchDescription([
           ComposableNodeContainer(
               name='pipeline_container',
               namespace='camera',
               package='rclcpp_components',
               executable='component_container',
               composable_node_descriptions=[
                   ComposableNode(
                       package='image_publisher',
                       plugin='image_publisher::ImagePublisher',
                       name='image_publisher',
                       namespace='camera',
                       parameters=[{
                           'filename': image,
                           'frame_id': 'camera_optical_frame',
                           'camera_info_url':
                               'package://image_publisher_tutorial/config/camera.yaml',
                       }],
                   ),
                   ComposableNode(
                       package='image_proc',
                       plugin='image_proc::RectifyNode',
                       name='rectify',
                       namespace='camera',
                       remappings=[('image', 'image_raw')],
                   ),
               ],
               output='screen',
           ),
       ])

Both components are loaded in the same container, in the ``camera`` namespace:

* ``image_publisher`` publishes ``/camera/image_raw`` and ``/camera/camera_info``, with the calibration loaded from the package with a ``package://`` URL.
* ``image_proc::RectifyNode`` subscribes to ``image`` and ``camera_info``.
  ``image`` is remapped to ``image_raw``, and it publishes the rectified image on ``/camera/image_rect``.

4. Install the files
^^^^^^^^^^^^^^^^^^^^

Add the dependencies to ``package.xml``:

.. code-block:: xml

   <exec_depend>image_proc</exec_depend>
   <exec_depend>image_publisher</exec_depend>
   <exec_depend>launch_ros</exec_depend>
   <exec_depend>rclcpp_components</exec_depend>

and install the two directories in ``CMakeLists.txt``, before ``ament_package()``:

.. code-block:: cmake

   install(DIRECTORY config launch
     DESTINATION share/${PROJECT_NAME})

5. Build and run
^^^^^^^^^^^^^^^^

Build the package from the root of your workspace, source it and start the launch file:

.. code-block:: console

   $ colcon build --packages-select image_publisher_tutorial
   $ source install/setup.bash
   $ ros2 launch image_publisher_tutorial pipeline.launch.py

In another terminal, compare the raw and the rectified images:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /camera/image_raw
   $ ros2 run rqt_image_view rqt_image_view /camera/image_rect

Since ``splash.png`` was not taken with a distorted camera, the rectified image looks distorted: rectification undoes the barrel distortion of the calibration, so the borders of the image are stretched outwards.

|raw| |rect|

.. |raw| image:: images/splash_raw.png
   :width: 49%

.. |rect| image:: images/splash_rect.png
   :width: 49%

.. note::

   ``image_proc::RectifyNode`` only subscribes to the camera when something subscribes to ``image_rect``, so ``/camera/image_rect`` is not published until ``rqt_image_view`` (or ``ros2 topic echo``) is started.
