Nodes and Components
====================

Each tool is available as an executable, for example ``ros2 run image_view image_view``, and as a component.
All of them subscribe to ``image``: remap it to the topic you want.

The tools that use ``image_transport`` have an ``image_transport`` parameter (string, default: ``raw``), the transport used to subscribe to the image, for example ``compressed``.

<<<<<<< HEAD
Parameters
^^^^^^^^^^
 * **autosize** (bool, default: false): Whether the window should autosize
   itself to the image or be resizeable by the user.
 * **window_name** (string, default: name of the image topic):
   The name of the display window.

image_view::ExtractImagesNode
-----------------------------
This tool also allows you to save images as jpg/png file from
streaming (ROS sensor_msgs/Image topic) to a file.
``image_saver`` node provide very similar functionalities,
such as providing service call to trigger the node to save
images, save images other than JPEG format, etc.

This tool allows you to save images as jpg/png file from streaming
(ROS sensor_msgs/Image topic) to a file. From command line, you
can run with:

.. code-block:: bash
    
    ros2 run image_view image_saver --ros-args -r image:=[your topic]

or see this answer to control the timing of capture.

Subscribed Topics
^^^^^^^^^^^^^^^^^
 * **image** (sensor_msgs/Image): Image topic to visualize.

Parameters
----------
 * **filename_format** (string, default: "frame%04i.jpg"): File name for
   saved images, you must add use '%04i' for sequence number.
 * **image_transport** (string, default: raw): Image transport to use.
 * **sec_per_frame** (double, default: 0.1): Seconds between saved frames.
=======
.. _ImageViewNode:
>>>>>>> be33f9a (Image view documentation (#1233))

image_view::ImageViewNode
-------------------------

Shows an image topic in a window.
Right-click on the window to save the displayed image.
Closing the window stops the node.
Executable: ``image_view``. Default node name: ``image_view_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): The image to show. Subscribed with the sensor data QoS (best effort).

Published Topics
^^^^^^^^^^^^^^^^
* **output** (sensor_msgs/msg/Image): The received images, unchanged.

Parameters
^^^^^^^^^^
<<<<<<< HEAD
 * **autosize** (bool, default: false): Whether the window should autosize
   itself to the image or be resizeable by the user.
 * **filename_format** (string, default: "frame%04i.jpg"): printf-style
   format for saved image names. Use to control name, location and format
   of saved images.
 * **image_transport** (string, default: raw): Image transport to use.
 * **window_name** (string, default: name of the image topic):
   The name of the display window.
=======
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.
* **window_name** (string, default: the resolved name of ``image``): Title of the window.
* **gui** (bool, default: true): If false, no window is opened.
* **autosize** (bool, default: false): If true, the window has the size of the image and cannot be resized.
* **width** (int, default: -1) and **height** (int, default: -1): Initial size of the window, if both are set and ``autosize`` is false.
* **filename_format** (string, default: ``frame{:04}.jpg``): Name of the saved images, in `std::format <https://en.cppreference.com/w/cpp/utility/format/spec>`_ syntax; ``{:04}`` is replaced by the image number.
  The extension selects the format, for example ``.png``.
* **colormap** (int, default: -1): Colormap for depth and floating point images: -1 for none, or a ``cv::ColormapTypes`` value from 0 (``AUTUMN``) to 11 (``HOT``), for example 2 for ``JET``. Can be changed at runtime.
* **min_image_value** (int, default: 0) and **max_image_value** (int, default: 0): Range of values shown for depth and floating point images. Can be changed at runtime.
  If both are equal, the range is 0 to 10 m: 0 to 10 for ``32FC1`` images (in meters) and 0 to 10000 for ``16UC1`` images (in millimeters).

.. note::

   Depth images cannot currently be shown, so ``colormap``, ``min_image_value`` and ``max_image_value`` have no visible effect. See :ref:`known-issues`.

.. _StereoViewNode:

image_view::StereoViewNode
--------------------------

Shows the left and right images of a stereo camera and their disparity image, in three windows called ``left``, ``right`` and ``disparity``.
The three images must have the same timestamp, or close timestamps with ``approximate_sync``.
Right-click on any window to save the three images, as ``left0000.jpg``, ``right0000.jpg``, ``disp0000.jpg``, ...
Executable: ``stereo_view``. Default node name: ``stereo_view_node``.

The topics are built from two names, ``stereo`` (the namespace of the stereo camera) and ``image`` (the name of the image), which must be remapped.
For example, with ``-r stereo:=/my_stereo_cam -r image:=image_rect_color``, it subscribes to ``/my_stereo_cam/left/image_rect_color``, ``/my_stereo_cam/right/image_rect_color`` and ``/my_stereo_cam/disparity``.

Every 15 seconds, it logs a warning if few synchronized triplets were received.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **<stereo>/left/<image>** (sensor_msgs/msg/Image): The left image.
* **<stereo>/right/<image>** (sensor_msgs/msg/Image): The right image.
* **<stereo>/disparity** (stereo_msgs/msg/DisparityImage): The disparity image computed from the left and right images, for example by ``stereo_image_proc``.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used to subscribe to the left and right images.
* **approximate_sync** (bool, default: false): Use approximate synchronization. Set to true if the three images do not have exactly the same timestamp.
* **queue_size** (int, default: 5): Size of the synchronization queue of each topic. Raise it if the disparity image takes long to compute, or if the network is slow.
* **autosize** (bool, default: true): If true, the windows have the size of the images and cannot be resized.
* **filename_format** (string, default: ``{}{:04}.jpg``): Name of the saved images, in ``std::format`` syntax. ``{}`` is replaced by ``left``, ``right`` or ``disp``, and ``{:04}`` by the image number.

.. _DisparityViewNode:

image_view::DisparityViewNode
-----------------------------

Shows a disparity image, color-mapped between its ``min_disparity`` and ``max_disparity``: the largest disparities, the closest points, are red.
The disparity image must be ``32FC1``, and its ``min_disparity`` and ``max_disparity`` fields must be set.
Executable: ``disparity_view``. Default node name: ``disparity_view_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (stereo_msgs/msg/DisparityImage): The disparity image. Subscribed with a reliable QoS, without ``image_transport``.

Parameters
^^^^^^^^^^
* **window_name** (string, default: the resolved name of ``image``): Title of the window.
* **autosize** (bool, default: false): If true, the window has the size of the image and cannot be resized.

.. _ImageSaverNode:
>>>>>>> be33f9a (Image view documentation (#1233))

image_view::ImageSaverNode
--------------------------

Saves images to files: all of them, on request, or between a start and an end (see :ref:`known-issues`).
If a ``camera_info`` topic is published next to the image, the calibration is also saved, in a ``.ini`` file with the same name as the image.
Executable: ``image_saver``. Default node name: ``image_saver_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): The images to save.
* **camera_info** (sensor_msgs/msg/CameraInfo): Optional. The calibration of the camera, in the same namespace as ``image``.

Services
^^^^^^^^
<<<<<<< HEAD
 * **save** (std_srvs/Empty): Save images, you need to set
   the ``save_all_images`` parameter to false.
 * **start** (std_srvs/Trigger): Start saving images.
 * **end** (std_srvs/Trigger): Stop saving images.

Parameters
----------
 * **encoding** (string, default:"bgr8"): Encoding type of input image topic.
 * **filename_format** (string, default: "left%04i.jpg"): File name for
   saved images, you can use '%04i' for sequence number, and '%s' for default
   file format, you can use 'jpg' ,'png', 'pgm' as filename suffixes.
 * **image_transport** (string, default: raw): Image transport to use.
 * **save_all_images** (bool, default: true): If set to false, images
   are only saved when 'save' service is called.
 * **stamped_filename** (bool, default: false): If set to true, a timestamp
   is appended to each filename.
 * **request_start_end** (bool, default: false): If set to true, the start
   and end services will be advertised and can be used to start and Stop
   saving images. NOTE: ``save_all_images`` must be set to true, or these
   services won't do anything.

image_view::StereoImageViewNode
-------------------------------
Viewer for stereo images. Shows the synchronized left/right image pair
and the disparity image (color-mapped) computed from them.
Node name is ``stereo_image_view``.

It is expected that ``<stereo>`` and ``<image>`` will be remapped to the
appropriate names (as show in :ref:`Viewing Stereo Images`).

Subscribed Topics
^^^^^^^^^^^^^^^^^
 * **<stereo>/left/<image>** (sensor_msgs/Image): The left image topic.
 * **<stereo>/right/<image>** (sensor_msgs/Image): The right image topic.
 * **<stereo>/disparity** (stereo_msgs/DisparityImage): The disparity image
   computed from the left/right stereo pair.

Parameters
^^^^^^^^^^
 * **approximate_sync** (bool, default: false): Whether to use approximate
   synchronization. Set to true if the left and right cameras do not
   produce exactly synced timestamps.
 * **autosize** (bool, default: false): Whether the window should autosize
   itself to the image or be resizeable by the user.
 * **filename_format** (string, default: "%s%04i.jpg"): printf-style
   format for saved image names. Use to control name, location and format
   of saved images. The string argument is "left" or "right".
 * **image_transport** (string, default: raw): Image transport to use.
 * **queue_size** (int, default: 5): Size of message queue for each
   synchronized topic. You may need to raise this if disparity processing
   takes too long, or if there are significant network delays.
=======
* **save** (std_srvs/srv/Empty): Save the next image. Only useful with ``save_all_image:=false``.
* **start** (std_srvs/srv/Trigger): Start saving images. Only with ``request_start_end:=true``.
* **end** (std_srvs/srv/Trigger): Stop saving images. Only with ``request_start_end:=true``.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.
* **filename_format** (string, default: ``left{:04}.{}``): Name of the saved images, in ``std::format`` syntax. ``{:04}`` is replaced by the image number and ``{}`` by ``jpg``.
  To save in another format, write the extension, for example ``image{:04}.png``.
* **encoding** (string, default: ``bgr8``): Encoding to which the images are converted before being saved.
* **save_all_image** (bool, default: true): If true, every image is saved. If false, an image is saved only when the ``save`` service is called.
* **request_start_end** (bool, default: false): If true, the ``start`` and ``end`` services are advertised and only the images received between them are saved. ``save_all_image`` must be true.
* **stamped_filename** (bool, default: false): If true, the current time, in nanoseconds, is added at the beginning of the file names.

.. _VideoRecorderNode:
>>>>>>> be33f9a (Image view documentation (#1233))

image_view::VideoRecorderNode
-----------------------------

Records an image topic to a video file, with OpenCV's ``cv::VideoWriter``.
By default it records an MJPEG video in an AVI container at 15 frames per second, to ``output.avi`` in the current directory.
The file is closed when the node is stopped, for example with ``Ctrl+C``.
Executable: ``video_recorder``. Default node name: ``video_recorder_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): The images to record. They must have a timestamp.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.
* **filename** (string, default: ``output.avi``): Path and name of the video file.
* **stamped_filename** (bool, default: false): If true, the current time, in nanoseconds, is added at the beginning of the file name.
* **fps** (double, default: 15.0): Frame rate of the video. Images closer than ``1 / fps`` seconds to the previous recorded one are skipped.
* **codec** (string, default: ``MJPG``): The `FOURCC <https://fourcc.org/codecs.php>`_ code of the codec, 4 characters. It must be supported by your OpenCV build.
* **encoding** (string, default: ``bgr8``): Encoding to which the images are converted before being recorded.
* **colormap** (int, default: -1): Colormap for depth images: -1 for none, or a ``cv::ColormapTypes`` value, for example 2 for ``JET``.
* **min_depth_range** (double, default: 0.0) and **max_depth_range** (double, default: 0.0): Range of depths recorded, for depth images.
* **use_dynamic_depth_range** (bool, default: false): If true, the range of depths is computed from each image.

.. _ExtractImagesNode:

image_view::ExtractImagesNode
-----------------------------

Saves images to files, at most one every ``sec_per_frame`` seconds.
It currently stops at startup, see :ref:`known-issues`; use ``image_saver`` instead.
Executable: ``extract_images``. Default node name: ``extract_images_node``.

Subscribed Topics
^^^^^^^^^^^^^^^^^
* **image** (sensor_msgs/msg/Image): The images to save.

Parameters
^^^^^^^^^^
* **image_transport** (string, default: ``raw``): Transport used to subscribe to ``image``.
* **filename_format** (string, default: ``frame{:04}.jpg``): Name of the saved images, in ``std::format`` syntax.
* **sec_per_frame** (double, default: 0.1): Minimum time between two saved images, in seconds.

extract_images_sync
-------------------

Python script that saves the images of several topics, synchronized by timestamp, as ``frame0000_0.jpg``, ``frame0000_1.jpg``, ...
It currently stops at startup, see :ref:`known-issues`.

Parameters
^^^^^^^^^^
* **inputs** (string array): The image topics to save.
* **filename_format** (string, default: ``frame%04i_%i.jpg``): Name of the saved images, in ``printf`` syntax: the first number is the image number, the second the index of the topic in ``inputs``.
* **sec_per_frame** (double, default: 0.0): Minimum time between two saved sets of images, in seconds. ``0`` saves all of them.
* **approximate_sync** (bool, default: false): Use approximate synchronization, with a tolerance of 0.1 seconds.
* **do_dynamic_scaling** (bool, default: false): Scale the values of depth and floating point images to the full range.
