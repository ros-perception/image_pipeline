image_publisher
===============

``image_publisher`` publishes an image file, a video file or a camera device as a ROS 2 image topic, together with a matching ``sensor_msgs/msg/CameraInfo``.

It is useful to test image processing nodes without a real camera: replay a single picture or a recorded video, optionally with a real calibration, and process it as if it came from a camera driver.

.. code-block:: console

<<<<<<< HEAD
   ros2 run image_publisher image_publisher /opt/ros/rolling/share/rviz/images/splash.png
=======
   $ ros2 run image_publisher image_publisher_node /path/to/image.png

The package provides a single ``image_publisher::ImagePublisher`` component, which is also available as the ``image_publisher_node`` executable.
See :doc:`components` for its topics and parameters, and :doc:`tutorials` to get started.
>>>>>>> ab74965 (Document image_publisher for ROS 2 (#1221))

.. toctree::
   :maxdepth: 2

   self
   components
   tutorials
   references
   Package information </standards>

1. Input sources
----------------

The ``filename`` parameter (or the first command line argument of ``image_publisher_node``) selects what is published:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Source
     - Example
     - Behavior
   * - Image file
     - ``/home/user/test.png``
     - The image is read once, with ``cv::imread()``, and published again and again.
       Any format OpenCV can read is supported (PNG, JPEG, BMP, TIFF, ...).
   * - Video file
     - ``/home/user/test.avi``
     - The frames are read one by one with ``cv::VideoCapture``.
       When the end of the video is reached, it starts again from the first frame.
   * - Camera device
     - ``0``
     - A number opens the corresponding camera device with ``cv::VideoCapture``, for example ``/dev/video0``.

The node first tries to read ``filename`` as an image.
If that fails, it opens it with ``cv::VideoCapture``, so any other source supported by your OpenCV build works too.

.. note::

   Images are always published with the ``bgr8`` encoding: grayscale images are converted to 3 channels, 16-bit images are converted to 8 bits and the alpha channel is dropped.

The image is published at a fixed rate, ``publish_rate`` (10 Hz by default), and not at the frame rate of a video: with a 30 fps video and the default rate, the video plays three times slower than real time.

2. Camera info
--------------

Every image is published together with a ``camera_info`` message that has the same header.
Its content depends on the ``camera_info_url`` parameter:

* If it is empty (the default), a camera info without distortion is generated from the size of the image.
  The optical center is the center of the image and the focal length is computed from the ``field_of_view`` parameter, in degrees: :math:`f = \frac{width / 2}{\tan(field\_of\_view / 2)}`.
  If ``field_of_view`` is ``0`` (the default), the focal length is set to ``1``, which is only a placeholder: set ``field_of_view`` if the camera info is used to compute anything.
* Otherwise, the calibration is loaded with `camera_info_manager <https://docs.ros.org/en/rolling/p/camera_info_manager/>`_ from the given URL, for example ``file:///home/user/calibration.yaml`` or ``package://my_robot/config/calibration.yaml``.
  This is the way to publish the same calibration as a real camera.
  If the file cannot be loaded, a warning is logged and the published camera info is all zeros.
  The size of the image is not checked against the size in the calibration file.

Unlike a camera driver, ``image_publisher`` does not provide a ``set_camera_info`` service, so it cannot be calibrated with ``camera_calibration``.

3. Changing parameters at runtime
---------------------------------

Most parameters can be changed while the node is running, with ``ros2 param set`` or any other parameter client:

* Changing ``filename``, ``field_of_view``, ``flip_horizontal`` or ``flip_vertical`` opens the source again.
* Changing ``publish_rate`` or ``camera_info_url`` restarts the timer and loads the camera info again.
* Changing ``frame_id`` applies to the next published image.
* ``retry``, ``timeout``, ``image_raw.enable_pub_plugins`` and the QoS overrides are only read at startup.

For example, to switch to another image:

.. code-block:: console

   $ ros2 param set /ImagePublisher filename /path/to/another_image.png

.. _known-issues:

4. Known issues
---------------

.. warning::

   ``flip_vertical`` does not do what its name says:

   .. list-table::
      :header-rows: 1

      * - ``flip_horizontal``
        - ``flip_vertical``
        - Result
      * - ``true``
        - ``false``
        - Mirrored left to right
      * - ``false``
        - ``true``
        - Rotated by 180 degrees (flipped in both directions)
      * - ``true``
        - ``true``
        - Mirrored upside down

   To mirror an image upside down, set both parameters to ``true``.

* At the end of a video file, one empty image (0x0 pixels) is published before the video starts again.
  Subscribers that cannot handle empty images should ignore them.
* If ``filename`` cannot be opened, an error is logged and nothing is published.
  The node keeps running, and a valid ``filename`` can be set at runtime.
  Use the ``retry`` and ``timeout`` parameters to retry automatically, for example when the file is created after the node starts.
  While it retries, the node is blocked and does not answer parameter changes.
