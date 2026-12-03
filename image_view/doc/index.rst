image_view
==========

``image_view`` provides simple tools to look at image topics and to save them to files: a viewer for images, a viewer for stereo pairs and disparity images, and tools to save images and record videos.

.. image:: images/image_view.png
   :width: 400px

.. code-block:: console

   $ ros2 run image_view image_view --ros-args -r image:=/camera/image_raw

For a more complete image viewer, see also `rqt_image_view <https://index.ros.org/p/rqt_image_view/>`_.
See :doc:`components` for the topics and parameters of each tool, and :doc:`tutorials` to get started.

.. toctree::
   :maxdepth: 2

   self
   components
   tutorials
   references
   Package information </standards>

1. Tools
--------

Each tool is an executable, and also a component that can be loaded in a container.

.. list-table::
   :header-rows: 1
   :widths: 22 33 45

   * - Executable
     - Component
     - Description
   * - ``image_view``
     - :ref:`image_view::ImageViewNode <ImageViewNode>`
     - Shows an image topic in a window. Right-click to save the image.
   * - ``stereo_view``
     - :ref:`image_view::StereoViewNode <StereoViewNode>`
     - Shows the left and right images of a stereo camera and their disparity image, synchronized.
   * - ``disparity_view``
     - :ref:`image_view::DisparityViewNode <DisparityViewNode>`
     - Shows a ``stereo_msgs/msg/DisparityImage``, color-mapped.
   * - ``image_saver``
     - :ref:`image_view::ImageSaverNode <ImageSaverNode>`
     - Saves images to files: all of them, on request with a service, or between a start and an end.
   * - ``video_recorder``
     - :ref:`image_view::VideoRecorderNode <VideoRecorderNode>`
     - Records an image topic to a video file.
   * - ``extract_images``
     - :ref:`image_view::ExtractImagesNode <ExtractImagesNode>`
     - Saves images to files, at most one every ``sec_per_frame`` seconds. Currently broken, see :ref:`known-issues`.
   * - ``extract_images_sync``
     - (Python script)
     - Saves synchronized images of several topics. Currently broken, see :ref:`known-issues`.

All the tools subscribe to a topic called ``image``: remap it to the topic you want, for example ``-r image:=/camera/image_raw``.

2. Viewing images
-----------------

``image_view`` converts the images for display:

* Color and monochrome images are shown as they are; ``rgb8`` and ``yuv422`` images are converted to ``bgr8``.
* Bayer images are shown as raw monochrome images, without debayering.
  To see them in color, debayer them with `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_.

To use less bandwidth, for example over WiFi, subscribe to a compressed transport with the ``image_transport`` parameter.
Remap ``image`` to the base topic, not to the ``compressed`` sub-topic:

.. code-block:: console

   $ ros2 run image_view image_view --ros-args -r image:=/camera/image_raw -p image_transport:=compressed

The ``compressed`` transport is provided by `image_transport_plugins <https://github.com/ros-perception/image_transport_plugins>`_, which must be installed on both computers.

``image_view`` subscribes with the sensor data QoS (best effort), so it receives images from both reliable and best effort publishers.
With large images or over a lossy network, a best effort subscription can lose many images, and the image is then updated only from time to time.

Right-click on the window to save the displayed image, as ``frame0000.jpg``, ``frame0001.jpg``, ... in the current directory; the ``filename_format`` parameter changes the name, the directory and the format.
Closing the window stops ``image_view``.

``image_view`` also republishes each image it receives on ``output``.
With ``gui:=false``, it opens no window.

3. Saving images and videos
---------------------------

``image_saver`` saves images to files, by default all of them, as ``left0000.jpg``, ``left0001.jpg``, ... in the current directory.
If a ``camera_info`` topic is published next to the image, it also saves the calibration in a ``.ini`` file with the same name, for example ``left0001.ini``.

It has three modes:

* **All images** (the default): every image received is saved.
* **On request**: with ``save_all_image:=false``, the next image is saved each time the ``save`` service (``std_srvs/srv/Empty``) is called.
* **Between a start and an end**: with ``request_start_end:=true``, the images whose timestamp is between the calls to the ``start`` and ``end`` services (``std_srvs/srv/Trigger``) are saved.
  This mode is currently broken, see :ref:`known-issues`.

``video_recorder`` records an image topic to a video file, by default ``output.avi``, an MJPEG video at 15 frames per second.
The file is closed when ``video_recorder`` is stopped with ``Ctrl+C``.

* The video always plays at ``fps`` frames per second, whatever the rate of the images.
  If the images arrive faster, ``video_recorder`` uses their timestamps to keep one image every ``1 / fps`` seconds.
  If they arrive slower, the video plays faster than real time.
* Images with a zero timestamp are never recorded.
* Depth images (``16UC1`` or ``32FC1``) are converted to color: set ``max_depth_range`` to the farthest depth to show (in millimeters for ``16UC1``, in meters for ``32FC1``) or ``use_dynamic_depth_range:=true``, and optionally a ``colormap``.
  Without them, depth images are recorded almost black.

.. _known-issues:

4. Known issues
---------------

* **image_view cannot show depth images.**
  ``16UC1`` and ``32FC1`` images are not displayed, and the log shows ``Unable to convert '32FC1' image for display: 'cv_bridge.cvtColorForDisplay() does not have an output encoding that is color or mono ...'``, at most once every 30 seconds.
  The ``colormap``, ``min_image_value`` and ``max_image_value`` parameters, which are meant for depth images, have no visible effect.
  Use ``rqt_image_view`` to view depth images.
* **The min_image_value and max_image_value parameters of image_view are integers.**
  Their description says double, but ``-p max_image_value:=5.0`` stops ``image_view`` with an ``InvalidParameterTypeException``.
  Give integer values, for example ``-p max_image_value:=5``.
* **extract_images stops at startup** with a ``ParameterNotDeclaredException`` (``transport``).
  Use ``image_saver`` instead.
* **extract_images_sync stops at startup** with ``TypeError: when declaring parameter named 'inputs' ...``.
* **image_saver stops with request_start_end:=true** when the first image arrives after a call to ``start``, with ``can't compare times with different time sources``.
* **stamped_filename of image_saver does not work with a directory.**
  The timestamp is added in front of the whole ``filename_format``: ``images/left0000.jpg`` becomes ``<timestamp>images/left0000.jpg``.
  The image is not saved, but the ``.ini`` calibration is, in a new ``<timestamp>images`` directory.
  Use ``stamped_filename`` only with a ``filename_format`` without a directory.
