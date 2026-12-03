Tutorials
=========

These tutorials use ``image_publisher`` as a camera: it publishes an image file as a camera driver would, with its camera info.
Install it, and ``image_proc``, if needed:

.. code-block:: console

   $ sudo apt install ros-rolling-image-publisher ros-rolling-image-proc

.. _`Remapping camera_info Topics`:

Remapping camera_info topics
----------------------------

Nodes that need the calibration of a camera subscribe to its images and its camera info together, with an ``image_transport`` camera subscriber.
They only take the image topic: the camera info topic is next to it, in the same namespace, and is named ``camera_info``.

* ``/my_camera/image`` comes with ``/my_camera/camera_info``.
* ``/my_camera/image_raw`` comes with ``/my_camera/camera_info``.

So remapping the image topic also remaps the camera info.
For example, publish an image on ``/my_camera/image``:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node \
       $(ros2 pkg prefix image_publisher)/share/image_publisher/launch/splash.png \
       --ros-args -r image_raw:=/my_camera/image

``image_publisher`` follows the same convention, and publishes its camera info on ``/my_camera/camera_info``.
Rectify it with ``rectify_node``, which subscribes to ``image`` and its camera info:

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args \
       -r image:=/my_camera/image -r image_rect:=/my_camera/image_rect

``rectify_node`` finds the camera info on ``/my_camera/camera_info`` by itself, and publishes ``/my_camera/image_rect``.
Check it with ``ros2 topic hz /my_camera/image_rect``.

Most ROS 2 camera drivers follow this convention, but some do not, and publish their camera info somewhere else.
Then remap the camera info topic that the node expects, with its *fully resolved* name.
For example, if the camera publishes its camera info on ``/another_ns/camera_info``:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node \
       $(ros2 pkg prefix image_publisher)/share/image_publisher/launch/splash.png \
       --ros-args -r image_raw:=/my_camera/image -r /my_camera/camera_info:=/another_ns/camera_info

``rectify_node`` expects ``/my_camera/camera_info``, so remap ``/my_camera/camera_info``:

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args \
       -r image:=/my_camera/image -r /my_camera/camera_info:=/another_ns/camera_info \
       -r image_rect:=/my_camera/image_rect

Remapping ``camera_info`` instead, with ``-r camera_info:=/another_ns/camera_info``, has no effect: the node still subscribes to ``/my_camera/camera_info``, and logs that the image and camera info topics ``do not appear to be synchronized``.

.. _`Using QoS Overrides`:

Using QoS overrides
-------------------

The publishers of the ``image_pipeline`` components use the system default QoS, which is the default of the middleware.
For example, it is reliable with a depth of 1 for Fast DDS and Cyclone DDS, transient local for Fast DDS and volatile for Cyclone DDS.
Their subscribers are compatible with the usual camera drivers: depending on the component, they use the sensor data QoS of `REP 2003 <https://ros.org/reps/rep-2003.html>`_, which is best effort, or the QoS of the publisher of the topic.

The QoS of the publishers can be changed with the `QoS overrides <https://design.ros2.org/articles/qos_configurability.html>`_ of ROS 2: parameters named ``qos_overrides.<topic>.publisher.<policy>``.
For example, this launch file publishes the image of ``image_publisher`` with best effort reliability and a depth of 100.
Save it as ``qos_overrides.launch.py``:

.. code-block:: python

   import os

   from ament_index_python.packages import get_package_share_directory
   from launch import LaunchDescription
   import launch_ros.actions


   def generate_launch_description():
       filename = os.path.join(get_package_share_directory('image_publisher'), 'launch',
                               'splash.png')
       return LaunchDescription([
           launch_ros.actions.Node(
               package='image_publisher', executable='image_publisher_node', output='screen',
               arguments=[filename],
               parameters=[{
                   'qos_overrides': {
                       '/camera/image_raw': {
                           'publisher': {
                               'reliability': 'best_effort',
                               'history': 'keep_last',
                               'depth': 100,
                           }
                       }
                   },
               }],
               remappings=[('image_raw', '/camera/image_raw')]),
       ])

Run it, and check the QoS of the publisher:

.. code-block:: console

   $ ros2 launch ./qos_overrides.launch.py

.. code-block:: console

   $ ros2 topic info /camera/image_raw -v
   Type: sensor_msgs/msg/Image

   Publisher count: 1

   Node name: ImagePublisher
   Node namespace: /
   Topic type: sensor_msgs/msg/Image
   Topic type hash: RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47
   Endpoint type: PUBLISHER
   GID: 01.0f.bc.65.e3.46.94.29.00.00.00.00.00.00.15.03
   QoS profile:
     Reliability: BEST_EFFORT
     History (Depth): KEEP_LAST (100)
     Durability: TRANSIENT_LOCAL
     Lifespan: Infinite
     Deadline: Infinite
     Liveliness: AUTOMATIC
     Liveliness lease duration: Infinite

   Subscription count: 0

Here the middleware is Fast DDS, hence the transient local durability.
The same override can be given on the command line:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node \
       $(ros2 pkg prefix image_publisher)/share/image_publisher/launch/splash.png \
       --ros-args -r image_raw:=/camera/image_raw \
       -p qos_overrides./camera/image_raw.publisher.reliability:=best_effort

A few things to note:

* The topic in the parameter name must be the fully resolved topic name: ``/camera/image_raw``, after the remapping, not ``image_raw``.
* Only ``reliability``, ``history`` and ``depth`` can be overridden. Other policies, like ``durability``, are ignored.
* ``image_transport`` publishers have one topic per transport, each with its own overrides, for example ``/camera/image_raw/compressed``. ``ros2 param list`` shows them all.
* The overrides are read when the node starts: they cannot be changed at runtime.
