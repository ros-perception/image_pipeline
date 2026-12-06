Graphical calibration
=====================

Start the camera driver, then open the calibration interface without a launch file:

.. code-block:: console

   ros2 run camera_calibration cameracalibrator

The Qt interface opens even if no camera or ``set_camera_info`` service is available.
An active graphical desktop and the ``python_qt_binding`` dependency are required.

.. image:: images/interactive_gui.png
   :alt: Qt calibration interface with camera topics, board settings, output location and progress
   :width: 100%

Select cameras and a calibration board
--------------------------------------

1. Select ``mono`` or ``stereo``. ``auto`` preserves the original behavior: the first
   incoming single image or synchronized stereo pair determines the mode.
2. Choose the image topics from the dropdowns. The list refreshes automatically and
   includes publishers of ``sensor_msgs/msg/Image``. You can also type a topic name
   before starting its publisher. Compressed topics require an image transport decoder.
3. Enter the board dimensions and square size in meters. For a chessboard, count
   **interior corners**, not squares. For ChArUco, count squares and also specify
   marker size and dictionary. Use **Add board** for multiple targets.
4. Choose the calibration archive location with the file chooser and press
   **Apply settings**. The configuration is applied as one ROS parameter transaction.

Stereo images require matching timestamps by default. Set **Stereo time tolerance**
to a positive number of seconds, such as ``0.05``, for approximate synchronization.
Use the same setting when reproducing a calibration from recorded data.

Changing topics, synchronization, lens model or board geometry starts a new collection.
The UI asks before discarding captured samples. Changing only the archive filename or
camera upload services preserves all samples and results. External parameter changes
follow the same rules, without a confirmation dialog.

Collect, calculate and save
---------------------------

Move the board across the image, vary its distance, and tilt it. The interface shows
the accepted sample count and horizontal, vertical, distance and angle coverage.
When enough varied views have been collected, **Calibrate** becomes available.

Calculation runs on a background thread while the window continues to update. The
status displays the actual stage and elapsed time. Countable work, such as detecting
corners or writing images, has a completed/total progress bar. OpenCV's intrinsic and
stereo solvers do not expose iteration progress; those stages use an animated busy
bar rather than an estimated percentage. Collection and configuration changes are
paused during calculation. If a calculation fails, its samples remain available for
retrying or collecting additional views. Wait for an active operation to finish before
closing the window; OpenCV solves cannot be interrupted safely.

**Save results** writes a ``.tar.gz`` archive containing the calibration YAML and sample
images. A monocular archive contains ``ost.yaml``; a stereo archive contains
``left.yaml`` and ``right.yaml``. Both contain ``ost.txt`` and the captured PNG files.
The destination folder is created if necessary. Saving to an existing archive requires
confirmation; an unsuccessful write does not replace the previous file.

Camera services are optional. Expand **Optional: write calibration to camera** to
configure complete ``SetCameraInfo`` service names and use **Commit to camera**.
Unavailable services and timeouts are reported in the interface; saving to disk remains
available.

ROS 2 parameters
----------------

The parameter values are the authoritative configuration. The UI uses
``set_parameters_atomically`` and reflects changes made through ROS parameter services.
Invalid combinations are rejected before subscriptions or collected samples change.
Parameters cannot be changed while calculation, saving or uploading is in progress.

.. list-table::
   :header-rows: 1
   :widths: 30 20 50

   * - Parameter
     - Type
     - Meaning
   * - ``mode``
     - string
     - ``auto``, ``mono`` or ``stereo``
   * - ``image_topic``, ``left_topic``, ``right_topic``
     - string
     - Raw image topic names; initially honor command-line remappings
   * - ``board_sizes``
     - string array
     - One ``NxM`` entry per target, such as ``['8x6']``
   * - ``square_sizes``
     - double array
     - One positive square side length in meters per target
   * - ``pattern``
     - string
     - ``chessboard``, ``circles``, ``acircles`` or ``charuco``
   * - ``marker_sizes``, ``aruco_dicts``
     - double/string arrays
     - ChArUco marker side lengths and dictionary names, one per target
   * - ``camera_model``
     - string
     - ``pinhole`` or ``fisheye``; fisheye with ChArUco is unsupported
   * - ``camera_name``
     - string
     - Camera name written into calibration output
   * - ``approximate_sync``
     - double
     - Stereo timestamp tolerance in seconds; zero means exact synchronization
   * - ``queue_size``
     - integer
     - Synchronizer queue setting, between 1 and 100; at least four entries are retained
   * - ``output_file``
     - string
     - Absolute ``.tar.gz`` filename; default is ``~/camera_calibration/calibrationdata.tar.gz``
   * - ``camera_info_service``, ``left_camera_info_service``, ``right_camera_info_service``
     - string
     - Services used by optional camera upload

For example, changes made externally are reflected in the open window:

.. code-block:: console

   ros2 param set /cameracalibrator image_topic /camera/image_raw
   ros2 param set /cameracalibrator board_sizes "['9x6']"
   ros2 param set /cameracalibrator square_sizes '[0.025]'
   ros2 param set /cameracalibrator output_file /tmp/my_camera.tar.gz

When changing the number of targets, update the corresponding arrays atomically
through a parameter client or apply the entire table in the UI. To reuse settings
across launches, use ``ros2 param dump`` and ``--ros-args --params-file``.
Existing non-ROS command-line board options initialize the interface; explicit ROS
parameter overrides take precedence.

Legacy interface
----------------

The original OpenCV window remains available with ``--opencv-ui``. The screenshots
and controls in the older monocular/stereo tutorials describe that window. Its
service checks, fixed save path and command-line configuration are unchanged:

.. code-block:: console

   ros2 run camera_calibration cameracalibrator --opencv-ui \
       --size 8x6 --square 0.025 --no-service-check \
       --ros-args -r image:=/camera/image_raw
