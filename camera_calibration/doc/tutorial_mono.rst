Tutorial: Monocular Calibration
===============================

This tutorial calibrates a monocular camera with ``cameracalibrator``, and sends the calibration to the camera driver.

Before starting
---------------

You need:

* A checkerboard with known dimensions, flat and rigid. This tutorial uses an 8x6 checkerboard (9x7 squares) with 108 mm squares:

  .. image:: images/check-108.png
     :width: 40%
     :alt: an 8x6 checkerboard

* A well lit area, with room to move the checkerboard in front of the camera.
* A camera driver publishing images.

Check that the camera publishes its images, and that it provides the ``set_camera_info`` service, which receives the calibration:

.. code-block:: console

   $ ros2 topic list | grep camera
   /camera/camera_info
   /camera/image_raw
   $ ros2 service list | grep set_camera_info
   /camera/set_camera_info

The topics of your camera may be in another namespace.
If the camera has no ``set_camera_info`` service, you can still calibrate it, see below.

1. Start the calibration
------------------------

Run ``cameracalibrator``, with the size of the checkerboard, and remap its ``image`` topic and its ``camera/set_camera_info`` service to the ones of the camera:

.. code-block:: console

   $ ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 --ros-args \
       -r image:=/camera/image_raw -r camera/set_camera_info:=/camera/set_camera_info

It checks the services, and opens the calibration window:

.. code-block:: console

   Waiting for service camera/set_camera_info ...
   OK
   Waiting for service left_camera/set_camera_info ...
   Service left_camera/set_camera_info not found.
   Waiting for service right_camera/set_camera_info ...
   Service right_camera/set_camera_info not found.

The ``left_camera`` and ``right_camera`` services are only used for stereo cameras.

If no service is found, ``cameracalibrator`` exits with ``RuntimeError: no camera service available``.
If your camera has no ``set_camera_info`` service, add ``--no-service-check`` to the options, before ``--ros-args``, and use **SAVE** instead of **COMMIT** at the end.

Hold the checkerboard in front of the camera: the window shows the detected corners in color.

.. image:: images/mono_0.png
   :alt: the calibration window with a detected checkerboard

If no corners are drawn, check the size of the checkerboard: count the interior corners, not the squares.

2. Move the checkerboard
------------------------

To get a good calibration, show the checkerboard in the whole field of view of the camera:

* on the left, right, top and bottom of the image (the **X** and **Y** bars),
* close to the camera, filling most of the image, and far from it (the **Size** bar),
* tilted to the left, right, top and bottom (the **Skew** bar).

|cal0007| |cal0009| |cal0011|

|cal0006| |cal0008| |cal0012|

.. |cal0007| image:: images/cal0007.png
   :width: 32%

.. |cal0009| image:: images/cal0009.png
   :width: 32%

.. |cal0011| image:: images/cal0011.png
   :width: 32%

.. |cal0006| image:: images/cal0006.png
   :width: 32%

.. |cal0008| image:: images/cal0008.png
   :width: 32%

.. |cal0012| image:: images/cal0012.png
   :width: 32%

Hold the checkerboard still at each position, as moving checkerboards give blurry images.
Each time the checkerboard is in a new position, the terminal prints a new sample:

.. code-block:: console

   *** Added sample 1, p_x = 0.765, p_y = 0.338, p_size = 0.203, skew = 0.111
   *** Added sample 2, p_x = 0.694, p_y = 0.246, p_size = 0.201, skew = 0.072

The bars of the sidebar grow as the samples cover more positions, and turn green when their range is covered.
When all the bars are green, or after 40 samples, the **CALIBRATE** button is enabled:

.. image:: images/mono_1.png
   :alt: the calibration window with the CALIBRATE button enabled

3. Calibrate
------------

Click **CALIBRATE**.
The calibration takes a few seconds, more with many samples.
When it is done, the terminal prints the calibration, and the window shows the rectified image:

.. image:: images/mono_2.png
   :alt: the calibration window showing the rectified image after calibration

A good calibration makes straight lines straight in the rectified image.
The sidebar shows ``lin.``, the linear error: how far the rectified corners of each row of the checkerboard are from a straight line, in pixels.
Show the checkerboard in several places, in particular close to the corners of the image, where the distortion is the largest: the linear error should stay small, a fraction of a pixel.

The **scale** slider under the image changes the scale of the rectified image.
At 0, the rectified image only contains valid pixels, and some pixels of the camera are cut out.
At 100, it contains all the pixels of the camera, with black borders where the rectified image has no pixels.

The calibration printed in the terminal looks like this:

.. code-block:: console

   **** Calibrating ****
   mono pinhole calibration...
   D = [-0.2970275990335524, 0.07971123149750552, 0.001098407300769963, -0.0003346931189877694, 0.0]
   K = [430.5933552849022, 0.0, 316.3903438587759, 0.0, 432.3707168014214, 240.06875655429062, 0.0, 0.0, 1.0]
   R = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
   P = [346.99181439770604, 0.0, 314.25984034319123, 0.0, 0.0, 388.53566671492297, 240.8862818102573, 0.0, 0.0, 0.0, 1.0, 0.0]
   None
   # oST version 5.0 parameters


   [image]

   width
   640

   height
   480

   [narrow_stereo]

   camera matrix
   430.593355 0.000000 316.390344
   0.000000 432.370717 240.068757
   0.000000 0.000000 1.000000

   distortion
   -0.297028 0.079711 0.001098 -0.000335 0.000000

   rectification
   1.000000 0.000000 0.000000
   0.000000 1.000000 0.000000
   0.000000 0.000000 1.000000

   projection
   346.991814 0.000000 314.259840 0.000000
   0.000000 388.535667 240.886282 0.000000
   0.000000 0.000000 1.000000 0.000000

``D`` holds the distortion coefficients, ``K`` the camera matrix with the focal lengths and the principal point, and ``P`` the projection matrix of the rectified image, which depends on the **scale** slider.

4. Save and commit
------------------

Click **SAVE** to keep the images and the calibration.
The terminal prints ``('Wrote calibration data to', '/tmp/calibrationdata.tar.gz')``.
The archive contains the images of the samples, ``left-0000.png``, ``left-0001.png``, and so on, ``ost.txt``, the calibration printed above, and ``ost.yaml``, the calibration in the format of ``camera_info_manager``:

.. code-block:: console

   $ tar xzf /tmp/calibrationdata.tar.gz ost.yaml
   $ head -4 ost.yaml
   image_width: 640
   image_height: 480
   camera_name: narrow_stereo
   camera_matrix:

Click **COMMIT** to send the calibration to the camera driver, with its ``set_camera_info`` service.
The window closes, and the driver publishes the new calibration in its ``camera_info``:

.. code-block:: console

   $ ros2 topic echo --once /camera/camera_info --field k
   [430.59335528   0.         316.39034386   0.         432.3707168
    240.06875655   0.           0.           1.        ]
   ---

Drivers that use ``camera_info_manager`` also write it in the file of their ``camera_info_url`` parameter, to load it the next time they start.
If your driver does not keep the calibration, give it the ``ost.yaml`` file from the archive, for example with ``camera_info_url:=file:///path/to/ost.yaml``.

5. Use the calibration
----------------------

The calibration does not change the images of the camera: use `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_ to rectify them with the new ``camera_info``.
