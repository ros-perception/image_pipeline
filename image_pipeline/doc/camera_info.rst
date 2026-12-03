.. _Camera Info:

Camera Info
===========

A camera publishes the calibration of its images in a ``sensor_msgs/msg/CameraInfo`` message, next to each image: ``image_raw`` comes with ``camera_info``.
The calibration is computed by `camera_calibration <https://docs.ros.org/en/rolling/p/camera_calibration/>`_, and used by `image_proc <https://docs.ros.org/en/rolling/p/image_proc/>`_ to rectify the images, and by `stereo_image_proc <https://docs.ros.org/en/rolling/p/stereo_image_proc/>`_ to compute depth from stereo images.
This page explains what its matrices mean.

Camera coordinate system
------------------------

The camera frame is an *optical frame*: z points forward, along the optical axis, x to the right and y down, as the x and y axes of the image.
It is a right-handed system, the same as in OpenCV.
The ``frame_id`` of the images and camera infos is the optical frame of the camera.

|coords|

.. |coords| image:: images/CameraCoords.png

The fields of CameraInfo
------------------------

* ``height``, ``width``: The size of the images used for the calibration, normally the full resolution of the camera.
* ``distortion_model`` and ``d``: The model and the coefficients of the lens distortion.
  ``plumb_bob`` has 5 coefficients (k1, k2, p1, p2, k3), ``rational_polynomial`` 8 (k1, k2, p1, p2, k3, k4, k5, k6), and ``equidistant``, for fisheye lenses, 4 (k1, k2, k3, k4).
* ``k``: The 3x3 camera matrix of the raw (distorted) images, with the focal lengths fx and fy and the principal point (cx, cy), in pixels:

  .. code-block:: text

     K = [fx  0 cx]
         [ 0 fy cy]
         [ 0  0  1]

* ``r``: The rectification matrix, a rotation applied to the camera frame. It is the identity for a monocular camera. For a stereo camera, it aligns the two cameras so that their image rows are aligned.
* ``p``: The 3x4 projection matrix of the rectified images:

  .. code-block:: text

     P = [fx'  0  cx' Tx]
         [ 0  fy' cy' Ty]
         [ 0   0   1   0]

  Its left 3x3 part, ``K'``, is the camera matrix of the rectified images. It may differ from ``K``.
  ``Tx`` and ``Ty`` are 0, except for the second camera of a stereo pair.
* ``binning_x``, ``binning_y`` and ``roi``: The subsampling and the region of interest of the images, when the camera does not publish its full resolution. 0 means no binning and the full image.

From a 3D point to the raw image
--------------------------------

The diagram below shows the images that can be computed from the camera info; the boxed matrices are in the message.

|camera_info|

.. |camera_info| image:: images/CameraInfo.png

A 3D point ``X'``, in the camera frame, projects to the raw image, going right to left along the top of the diagram:

.. code-block:: text

   x  = (X'/Z', Y'/Z')   projection onto the normalized image
   x* = d(x)             distortion, with the coefficients D
   q  = K [x*, 1]        pixel in the raw image

This is what ``cv2.projectPoints`` does with ``K`` and ``D``.

Rectification
-------------

Rectification computes an image without distortion, and, for a stereo camera, with aligned rows.
Each pixel of the raw image goes through ``K``, ``D``, ``R`` and ``K'``, along the bottom of the diagram:
``K`` and ``D`` give the normalized undistorted image, ``R`` rotates it, and ``K'`` gives the pixel of the rectified image.

As a result, a 3D point projects to the rectified image with ``P``:

.. code-block:: text

   [u, v, w] = P [X, Y, Z, 1]
   (x, y)    = (u/w, v/w)

where ``[X, Y, Z]`` is the point in the rectified frame of the camera, which is the camera frame rotated by ``R``.

Monocular cameras
^^^^^^^^^^^^^^^^^

``R`` is the identity, and ``P = [K' | 0]``: the point is in the camera frame.

``K'`` sets the scale of the rectified image.
``camera_calibration`` computes it with ``cv2.getOptimalNewCameraMatrix`` and the **scale** slider of the calibration window: at 0, the default, the rectified image only contains valid pixels, so ``K'`` is a little different from ``K``.

Stereo cameras
^^^^^^^^^^^^^^

The two cameras have their own ``K``, ``D``, ``R`` and ``P``.
Their ``R`` rotate both cameras to the same orientation, so that a point of the scene is on the same row in both rectified images, and their ``P`` have the same ``K'``.

The fourth column of ``P`` gives the position of the second camera: ``Tx = -fx' * B``, where ``B`` is the baseline, the distance between the two cameras.
``Tx`` is 0 for the first camera, usually the left one.

With ``[X, Y, Z]`` a point in the rectified frame of the *first* camera, ``P`` of each camera gives its pixel in each rectified image.
The two pixels are on the same row, and their horizontal distance is the disparity ``d = fx' * B / Z``, from which ``stereo_image_proc`` computes the depth.
