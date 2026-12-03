Tutorial: Stereo Calibration
============================

This tutorial calibrates a stereo camera with ``cameracalibrator``: the intrinsics of both cameras, and their position relative to each other.
It then sends the calibration to the camera driver, and checks it with ``cameracheck``.

Before starting
---------------

You need:

* A checkerboard with known dimensions, flat and rigid. This tutorial uses an 8x6 checkerboard (9x7 squares) with 108 mm squares.
* A well lit area, with room to move the checkerboard in front of the camera.
* A stereo camera driver publishing the left and right images.

Check the topics and the ``set_camera_info`` services of the camera:

.. code-block:: console

   $ ros2 topic list | grep stereo
   /stereo/left/camera_info
   /stereo/left/image_raw
   /stereo/right/camera_info
   /stereo/right/image_raw
   $ ros2 service list | grep set_camera_info
   /stereo/left/set_camera_info
   /stereo/right/set_camera_info

The topics of your camera may be in another namespace.

The left and right images must be taken at the same time.
Most stereo cameras trigger both cameras together, and the left and right images have the same timestamp.
If you use two independent cameras, their images have different timestamps: see `Unsynchronized cameras`_ below.

1. Start the calibration
------------------------

Run ``cameracalibrator`` with the size of the checkerboard, and remap its ``left`` and ``right`` topics and its ``left_camera/set_camera_info`` and ``right_camera/set_camera_info`` services to the ones of the camera:

.. code-block:: console

   $ ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.108 --ros-args \
       -r left:=/stereo/left/image_raw -r right:=/stereo/right/image_raw \
       -r left_camera/set_camera_info:=/stereo/left/set_camera_info \
       -r right_camera/set_camera_info:=/stereo/right/set_camera_info

It checks the services, and opens the calibration window, with the left image on the left and the right image on the right:

.. code-block:: console

   Waiting for service camera/set_camera_info ...
   Service camera/set_camera_info not found.
   Waiting for service left_camera/set_camera_info ...
   OK
   Waiting for service right_camera/set_camera_info ...
   OK

.. image:: images/stereo_0.png
   :alt: the calibration window of a stereo camera, with the checkerboard detected in both images

A sample is only taken when the checkerboard is detected in both images.

2. Move the checkerboard
------------------------

As for a :doc:`monocular camera <tutorial_mono>`, show the checkerboard in the whole field of view: on the left, right, top and bottom, close and far, and tilted, until the **CALIBRATE** button is enabled.
Keep the checkerboard in the field of view of both cameras.

.. image:: images/stereo_1.png
   :alt: the calibration window of a stereo camera, with the CALIBRATE button enabled

3. Calibrate
------------

Click **CALIBRATE**.
``cameracalibrator`` calibrates each camera, then the stereo camera, and prints the calibration of the left and right cameras:

.. code-block:: console

   **** Calibrating ****
   mono pinhole calibration...
   mono pinhole calibration...
   stereo pinhole calibration...
   Stereo RMS re-projection error: 0.35015401889963454

   Left:
   D = [-0.30016854344801286, 0.0870492872202543, 0.0007915464636611279, -0.0002323786708804325, 0.0]
   K = [430.62438008395605, 0.0, 316.0087101103839, 0.0, 432.5444163031383, 240.0841500310103, 0.0, 0.0, 1.0]
   R = [0.9999979917793554, -0.0002487415842655928, -0.001988608780109303, 0.0002463050082606477, 0.9999992188423862, -0.0012254176677392616, 0.0019889120390244744, 0.0012249254025281913, 0.9999972718896084]
   P = [390.35637996728656, 0.0, 315.0268020629883, 0.0, 0.0, 390.35637996728656, 242.42045211791992, 0.0, 0.0, 0.0, 1.0, 0.0]

   Right:
   D = [-0.2999835324171045, 0.08623477688085551, 0.0008183760533753364, -0.0006288154504911989, 0.0]
   K = [430.5423668498287, 0.0, 316.33009716522673, 0.0, 432.55458316117534, 241.11112966601823, 0.0, 0.0, 1.0]
   R = [0.9999989494241767, -0.00031198242806292005, -0.0014155626116246587, 0.00031371650225678555, 0.9999992005388815, 0.0012249504292299203, 0.0014151793169282223, -0.0012253932276778592, 0.9999982478379342]
   P = [390.35637996728656, 0.0, 315.0268020629883, -35.17369584006538, 0.0, 390.35637996728656, 242.42045211791992, 0.0, 0.0, 0.0, 1.0, 0.0]
   self.T = [-0.09010653006460048, 2.811168356708495e-05, 0.00012755156902375254]
   self.R = [0.9999998331427685, 6.670842334596489e-05, -0.0005738156685107548, -6.811418952754301e-05, 0.9999969959696029, -0.0024501861617569655, 0.0005736504966952915, 0.002450224837914884, 0.9999968336566628]

followed by the same calibration in the text format of the OST calibration tool.

For each camera:

* ``D`` and ``K`` are its distortion coefficients and its camera matrix.
* ``R`` is the rotation that aligns it with the other camera, so that the same point of the scene is on the same row in both rectified images.
* ``P`` is the projection matrix of its rectified image. ``P[3]`` of the right camera is ``-fx * baseline``, where the baseline is the distance between the two cameras: here ``35.17 / 390.36 = 0.090`` m.

``self.R`` and ``self.T`` are the rotation and the translation, in meters, from the frame of the left camera to the frame of the right camera.
The length of ``self.T`` is the baseline: check that it matches the actual distance between the cameras.

The window now shows the rectified images:

.. image:: images/stereo_2.png
   :alt: the rectified left and right images after calibration

The sidebar shows ``epi.``, the epipolar error: the vertical distance between the same corner of the checkerboard in the left and right rectified images, in pixels.
As a rule of thumb, an epipolar error below 0.25 pixels is acceptable, and below 0.1 pixels excellent.
Show the checkerboard in several places to check it.

The **scale** slider under the images changes the scale of the rectified images, from 0, with only valid pixels, to 100, with all the pixels of the cameras:

.. image:: images/stereo_3.png
   :alt: the rectified images with the scale slider at 100

4. Save and commit
------------------

Click **SAVE** to keep the images and the calibration in ``/tmp/calibrationdata.tar.gz``.
The archive contains the images of the samples, ``left-0000.png``, ``right-0000.png``, and so on, ``ost.txt``, and the calibration of each camera in the format of ``camera_info_manager``, ``left.yaml`` and ``right.yaml``.

Click **COMMIT** to send the calibration of each camera to the driver, with the ``set_camera_info`` services.
The window closes, and the driver publishes the new calibration in the ``camera_info`` of each camera.

5. Check the calibration
------------------------

``cameracheck`` measures the calibration on the rectified images.
Rectify the images of each camera with the ``rectify_node`` of `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_, in two terminals:

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args -r __ns:=/stereo/left -r image:=image_raw

.. code-block:: console

   $ ros2 run image_proc rectify_node --ros-args -r __ns:=/stereo/right -r image:=image_raw

They publish ``/stereo/left/image_rect`` and ``/stereo/right/image_rect``.
This works for monochrome cameras.
The images of a color camera must be debayered first, for example with ``image_proc.launch.py``, but until `#1232 <https://github.com/ros-perception/image_pipeline/pull/1232>`_ is released, its rectification after debayering publishes nothing.

Then run ``cameracheck``, with the rectified images and the camera infos of both cameras:

.. code-block:: console

   $ ros2 run camera_calibration cameracheck --size 8x6 --square 0.108 --ros-args \
       -r stereo/left/image_rect:=/stereo/left/image_rect \
       -r stereo/left/camera_info:=/stereo/left/camera_info \
       -r stereo/right/image_rect:=/stereo/right/image_rect \
       -r stereo/right/camera_info:=/stereo/right/camera_info

For each image pair where it finds the checkerboard, it prints the epipolar error and the size of a square of the checkerboard, measured with the stereo camera:

.. code-block:: console

   [INFO] [1796245071.559801581] [cameracheck]: epipolar error: 0.096690 pixels   dimension: 0.109723 m
   [INFO] [1796245071.692977893] [cameracheck]: epipolar error: 0.115869 pixels   dimension: 0.109773 m

The dimension should be close to the actual size of the squares, here 0.108 m.

Unsynchronized cameras
----------------------

If the left and right images do not have exactly the same timestamp, ``cameracalibrator`` receives no image pair, and the window stays empty.
Use ``--approximate`` to pair images with close timestamps, for example within 0.01 seconds:

.. code-block:: console

   $ ros2 run camera_calibration cameracalibrator --approximate 0.01 --size 8x6 --square 0.108 --ros-args \
       -r left:=/stereo/left/image_raw -r right:=/stereo/right/image_raw \
       -r left_camera/set_camera_info:=/stereo/left/set_camera_info \
       -r right_camera/set_camera_info:=/stereo/right/set_camera_info

If the window is still empty or rarely updated, increase it.
Keep the checkerboard still: with unsynchronized cameras, a moving checkerboard is not at the same place in the left and right images, which spoils the calibration.
