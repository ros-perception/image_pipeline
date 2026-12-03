Tutorials
=========

These tutorials use `image_publisher <https://docs.ros.org/en/rolling/p/image_publisher/>`_ to publish a picture as if it came from a camera, so they can be done without a camera.
With a camera, skip the first step and use the topic of your camera instead of ``/camera/image_raw``.

Install ``image_publisher`` if needed:

.. code-block:: console

   $ sudo apt install ros-rolling-image-publisher

Viewing and saving an image
---------------------------

1. In a terminal, publish a picture on ``/camera/image_raw``, 10 times per second:

   .. code-block:: console

      $ ros2 run image_publisher image_publisher_node \
          $(ros2 pkg prefix --share image_publisher)/launch/splash.png \
          --ros-args -r __ns:=/camera

2. In another terminal, show it:

   .. code-block:: console

      $ ros2 run image_view image_view --ros-args -r image:=/camera/image_raw

   A window called ``/camera/image_raw`` opens and shows the picture.

3. Right-click on the window to save the image.
   ``image_view`` logs the name of the file, in the directory where it was started:

   .. code-block:: console

      [INFO] [image_view_node]: Saved image frame0000.jpg

   To save in another format or directory, start ``image_view`` with a ``filename_format``, for example ``-p filename_format:=/tmp/camera_{:04}.png``.

4. Close the window to stop ``image_view``.

Saving images on request
------------------------

``image_saver`` can save an image only when a service is called, for example to take a snapshot from a script.

1. Publish a picture on ``/camera/image_raw``, as in the previous tutorial:

   .. code-block:: console

      $ ros2 run image_publisher image_publisher_node \
          $(ros2 pkg prefix --share image_publisher)/launch/splash.png \
          --ros-args -r __ns:=/camera

2. In another terminal, in an empty directory, start ``image_saver`` with ``save_all_image`` set to false, so that it only saves images on request:

   .. code-block:: console

      $ mkdir snapshots && cd snapshots
      $ ros2 run image_view image_saver --ros-args \
          -r image:=/camera/image_raw \
          -p save_all_image:=false \
          -p filename_format:=snapshot{:04}.png

3. In a third terminal, call the ``save`` service twice:

   .. code-block:: console

      $ ros2 service call /save std_srvs/srv/Empty
      $ ros2 service call /save std_srvs/srv/Empty

   Each call saves the next image:

   .. code-block:: console

      $ ls snapshots
      snapshot0000.ini  snapshot0000.png  snapshot0001.ini  snapshot0001.png

   ``image_publisher`` also publishes ``/camera/camera_info``, so ``image_saver`` saves the calibration next to each image, in ``.ini`` files.

Recording a video
-----------------

1. Publish a picture on ``/camera/image_raw``, as in the first tutorial:

   .. code-block:: console

      $ ros2 run image_publisher image_publisher_node \
          $(ros2 pkg prefix --share image_publisher)/launch/splash.png \
          --ros-args -r __ns:=/camera

2. In another terminal, record it.
   ``image_publisher`` publishes 10 images per second, so set ``fps`` to 10 to get a video that plays in real time:

   .. code-block:: console

      $ ros2 run image_view video_recorder --ros-args \
          -r image:=/camera/image_raw \
          -p fps:=10.0 -p filename:=camera.avi
      [INFO] [video_recorder_node]: Waiting for topic /camera/image_raw...
      [INFO] [video_recorder_node]: Starting to record MJPG video at 260x400@10.00 fps. Press Ctrl+C to stop recording.

3. After a few seconds, press ``Ctrl+C`` to stop recording:

   .. code-block:: console

      Video saved as: camera.avi

   Open ``camera.avi`` with any video player.
