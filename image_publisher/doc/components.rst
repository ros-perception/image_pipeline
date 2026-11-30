Nodes and Components
====================

image_publisher::ImagePublisher
-------------------------------
Component that publishes an image file, a video file or a camera device as a
``sensor_msgs/msg/Image`` topic, together with a ``sensor_msgs/msg/CameraInfo``.
See :doc:`index` for a description of the input sources and of the camera info.

Also available as the standalone executable ``image_publisher_node``, which takes
the value of the ``filename`` parameter as its first argument:

.. code-block:: console

   $ ros2 run image_publisher image_publisher_node /path/to/image.png

The default name of the node is ``ImagePublisher``.

Published Topics
^^^^^^^^^^^^^^^^
 * **image_raw** (sensor_msgs/msg/Image): The image, with the ``bgr8`` encoding.
   It is published with `image_transport <https://docs.ros.org/en/rolling/p/image_transport/>`_,
   so the installed transport plugins also publish on topics such as ``image_raw/compressed``.
 * **camera_info** (sensor_msgs/msg/CameraInfo): The camera info, published along with each image.

Parameters
^^^^^^^^^^
 * **filename** (string, default: ""): Image file, video file or camera device number to publish.
   ``image_publisher_node`` uses its first command line argument as default value.
 * **publish_rate** (double, default: 10.0): Rate at which the image is published (Hz).
   It must be greater than 0.
 * **frame_id** (string, default: "camera"): Frame id of the published image and camera info.
 * **camera_info_url** (string, default: ""): URL of the calibration file to load
   with ``camera_info_manager``, for example ``file:///path/to/calibration.yaml``.
   If empty, a camera info is generated from the size of the image and ``field_of_view``.
   If the file cannot be loaded, a warning is logged and the published camera info is all zeros.
 * **field_of_view** (double, default: 0.0): Horizontal field of view of the camera, in degrees,
   used to compute the focal length of the generated camera info.
   ``0`` sets the focal length to ``1``.
   Ignored if ``camera_info_url`` is set.
 * **flip_horizontal** (bool, default: false): Mirror the image left to right.
 * **flip_vertical** (bool, default: false): Rotate the image by 180 degrees, or, together with
   ``flip_horizontal``, mirror it upside down. See :ref:`the known issues <known-issues>`.
 * **retry** (bool, default: false): If ``filename`` cannot be opened, keep trying to open it.
 * **timeout** (int, default: 2000): Time to wait between two attempts when ``retry`` is enabled (ms).
 * **image_raw.enable_pub_plugins** (string array, default: all the installed plugins):
   The image_transport plugins to publish with, for example ``['image_transport/raw']``.
 * **qos_overrides./image_raw.publisher.{depth,history,reliability}**: Override the QoS of the
   ``image_raw`` publisher, which uses the system default QoS.
   The ``camera_info`` publisher is not affected. See
   `Configuring QoS overrides <https://docs.ros.org/en/rolling/ROS-Framework/interfaces/topics/Working-with-topics/Configuring-QoS-Overrides.html>`_.

``retry``, ``timeout``, ``image_raw.enable_pub_plugins`` and the QoS overrides are only read at startup.
All the other parameters can be changed at runtime.
