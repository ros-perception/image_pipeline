# Copyright (c) 2026, Tran Hoai Phu
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#   * Redistributions of source code must retain the above copyright
#     notice, this list of conditions and the following disclaimer.
#   * Redistributions in binary form must reproduce the above copyright
#     notice, this list of conditions and the following disclaimer in
#     the documentation and/or other materials provided with the distribution.
#   * Neither the name of the copyright holder nor the names of its
#     contributors may be used to endorse or promote products derived
#     from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

from camera_calibration.calibrator import (
    CalibrationException,
    CAMERA_MODEL,
    ChessboardInfo,
    Patterns,
)
from camera_calibration.mono_calibrator import MonoCalibrator
from camera_calibration.stereo_calibrator import StereoCalibrator
import cv2
import numpy
import pytest


IMAGE_SIZE = (640, 480)
K_TRUE = numpy.array(
    [[320.0, 0.0, 320.0], [0.0, 320.0, 240.0], [0.0, 0.0, 1.0]], dtype=numpy.float64
)
D_FISHEYE_TRUE = numpy.array([[0.05], [-0.02], [0.005], [-0.001]], dtype=numpy.float64)
T_STEREO_TRUE = numpy.array([[-0.10], [0.0], [0.0]], dtype=numpy.float64)
POSES = [
    ([0.0, 0.0, 0.0], [-0.09, -0.10, 0.42]),
    ([0.25, 0.10, 0.05], [-0.14, -0.10, 0.40]),
    ([-0.25, 0.15, -0.10], [-0.04, -0.12, 0.46]),
    ([0.15, -0.25, 0.20], [-0.12, -0.08, 0.42]),
    ([-0.20, -0.20, 0.15], [-0.06, -0.10, 0.45]),
    ([0.30, -0.10, -0.15], [-0.13, -0.09, 0.43]),
    ([-0.10, 0.28, 0.20], [-0.05, -0.11, 0.44]),
    ([0.20, 0.22, -0.12], [-0.09, -0.09, 0.39]),
]


def _make_charuco_board():
    return ChessboardInfo('charuco', 7, 5, 0.04, 0.03, '4x4_50')


def _render_charuco_board(board_info):
    if hasattr(board_info.charuco_board, 'generateImage'):
        return board_info.charuco_board.generateImage((700, 500))
    return board_info.charuco_board.draw((700, 500))


def _generate_fisheye_charuco_image(board_info, board_img, rvec, tvec, k_mat, d_vec, size):
    width, height = size
    us, vs = numpy.meshgrid(
        numpy.arange(width, dtype=numpy.float64),
        numpy.arange(height, dtype=numpy.float64),
    )
    pts = numpy.stack([us, vs], axis=-1).reshape(-1, 1, 2)
    rays = cv2.fisheye.undistortPoints(pts, k_mat, d_vec).reshape(-1, 2)
    d_c = numpy.concatenate([rays, numpy.ones((rays.shape[0], 1), dtype=numpy.float64)], axis=1)

    rot, _ = cv2.Rodrigues(numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1))
    trans = numpy.asarray(tvec, dtype=numpy.float64).reshape(3)
    normal = rot[:, 2]
    denom = d_c @ normal
    num = float(trans @ normal)
    lam = numpy.where(numpy.abs(denom) > 1e-6, num / denom, -1.0)
    p_c = d_c * lam[:, None]
    p_b = (p_c - trans[None, :]) @ rot

    board_w_m = board_info.n_cols * board_info.dim
    board_h_m = board_info.n_rows * board_info.dim
    bh, bw = board_img.shape[:2]
    map_x = (p_b[:, 0] / board_w_m * bw).reshape(height, width).astype(numpy.float32)
    map_y = (p_b[:, 1] / board_h_m * bh).reshape(height, width).astype(numpy.float32)
    invalid = (lam <= 0).reshape(height, width)
    map_x[invalid] = -1.0
    map_y[invalid] = -1.0
    return cv2.remap(
        board_img,
        map_x,
        map_y,
        cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=255,
    )


def _fisheye_flags():
    return cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW


def test_mono_fisheye_charuco():
    board_info = _make_charuco_board()
    board_img = _render_charuco_board(board_info)
    images = [
        _generate_fisheye_charuco_image(
            board_info, board_img, rvec, tvec, K_TRUE, D_FISHEYE_TRUE, IMAGE_SIZE
        )
        for rvec, tvec in POSES
    ]

    mc = MonoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    mc.set_cammodel(CAMERA_MODEL.FISHEYE)
    mc.cal(images)

    assert mc.calibrated
    assert numpy.linalg.norm(mc.intrinsics - K_TRUE, ord=numpy.inf) < 5.0
    assert mc.distortion.size == 4
    msg = mc.as_message()
    assert msg.distortion_model == 'equidistant'
    assert 'distortion_model: equidistant' in mc.yaml()
    assert 'cols: 4' in mc.yaml()

    lin_errs = [mc.linear_error_from_image(img) for img in images]
    lin_errs = [e for e in lin_errs if e is not None]
    assert lin_errs
    assert sum(lin_errs) / len(lin_errs) < 0.5

    remapped = mc.remap(images[0])
    assert remapped.shape == images[0].shape

    pts_2d = numpy.array([[320.0, 240.0], [200.0, 150.0]], dtype=numpy.float32)
    undist_2d = mc.undistort_points(pts_2d)
    assert undist_2d.shape == (2, 1, 2)
    assert numpy.allclose(undist_2d, mc.undistort_points(pts_2d.reshape(-1, 1, 2)))

    mc2 = MonoCalibrator([board_info], pattern=Patterns.ChArUco)
    mc2.set_cammodel(CAMERA_MODEL.FISHEYE)
    mc2.from_message(msg)
    assert numpy.allclose(mc2.intrinsics, mc.intrinsics)
    assert numpy.allclose(mc2.distortion, mc.distortion)


def test_mono_fisheye_charuco_partial_views():
    board_info = _make_charuco_board()
    obj_all = board_info.charuco_chessboard_corners().reshape(-1, 3).astype(numpy.float64)

    subsets = [
        numpy.arange(0, 24),
        numpy.arange(2, 24),
        numpy.arange(0, 20),
        numpy.arange(4, 24),
        numpy.arange(1, 21),
        numpy.arange(3, 23),
        numpy.arange(0, 18),
        numpy.arange(6, 24),
    ]
    good = []
    for (rvec, tvec), sub in zip(POSES, subsets):
        obj_pts = obj_all[sub].reshape(-1, 1, 3)
        img_pts, _ = cv2.fisheye.projectPoints(
            obj_pts,
            numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1),
            numpy.asarray(tvec, dtype=numpy.float64).reshape(3, 1),
            K_TRUE,
            D_FISHEYE_TRUE,
        )
        good.append(
            (img_pts.astype(numpy.float32), sub.astype(numpy.int32).reshape(-1, 1), board_info)
        )

    mc = MonoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    mc.set_cammodel(CAMERA_MODEL.FISHEYE)
    mc.size = IMAGE_SIZE
    mc.cal_fromcorners(good)

    assert numpy.linalg.norm(mc.intrinsics - K_TRUE, ord=numpy.inf) < 1e-3
    assert numpy.linalg.norm(mc.distortion - D_FISHEYE_TRUE, ord=numpy.inf) < 5e-3


def test_stereo_fisheye_charuco():
    board_info = _make_charuco_board()
    board_img = _render_charuco_board(board_info)
    limages = []
    rimages = []
    for rvec, tvec in POSES:
        limages.append(
            _generate_fisheye_charuco_image(
                board_info, board_img, rvec, tvec, K_TRUE, D_FISHEYE_TRUE, IMAGE_SIZE
            )
        )
        rimages.append(
            _generate_fisheye_charuco_image(
                board_info,
                board_img,
                rvec,
                numpy.asarray(tvec) + T_STEREO_TRUE.ravel(),
                K_TRUE,
                D_FISHEYE_TRUE,
                IMAGE_SIZE,
            )
        )

    sc = StereoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    sc.set_cammodel(CAMERA_MODEL.FISHEYE)
    sc.cal(limages, rimages)

    assert sc.calibrated
    assert numpy.linalg.norm(sc.l.intrinsics - K_TRUE, ord=numpy.inf) < 10.0
    assert numpy.linalg.norm(sc.r.intrinsics - K_TRUE, ord=numpy.inf) < 10.0
    assert numpy.linalg.norm(sc.R - numpy.eye(3), ord=numpy.inf) < 0.05
    assert numpy.linalg.norm(sc.T - T_STEREO_TRUE, ord=numpy.inf) < 0.01

    l_msg, r_msg = sc.as_message()
    assert l_msg.distortion_model == 'equidistant'
    assert r_msg.distortion_model == 'equidistant'

    epi = sc.epipolar_error_from_images(limages[0], rimages[0])
    assert epi is not None
    assert numpy.isfinite(epi) and epi < 5.0

    # Partial detection in one stereo view should still compute epipolar error on common IDs
    occluded_left = limages[0].copy()
    occluded_left[:, :330] = 255
    _, lco_occ, _, _, _, _ = sc.downsample_and_detect(occluded_left)
    _, rco_full, _, _, _, _ = sc.downsample_and_detect(rimages[0])
    assert lco_occ is not None and rco_full is not None
    assert 0 < len(lco_occ) < len(rco_full)
    partial_epi = sc.epipolar_error_from_images(occluded_left, rimages[0])
    assert partial_epi is not None
    assert numpy.isfinite(partial_epi) and partial_epi < 5.0

    assert sc.l.remap(limages[0]).shape == limages[0].shape
    assert sc.r.remap(rimages[0]).shape == rimages[0].shape


def test_stereo_fisheye_charuco_partial_and_mismatched_ids():
    board_info = _make_charuco_board()
    obj_all = board_info.charuco_chessboard_corners().reshape(-1, 3).astype(numpy.float64)

    left_subsets = [
        numpy.arange(0, 24),
        numpy.arange(0, 20),
        numpy.arange(2, 24),
        numpy.arange(0, 22),
        numpy.arange(4, 24),
        numpy.arange(1, 21),
        numpy.arange(0, 18),
        numpy.arange(3, 24),
    ]
    right_subsets = [
        numpy.arange(0, 24),
        numpy.arange(4, 24),
        numpy.arange(0, 20),
        numpy.arange(2, 24),
        numpy.arange(0, 20),
        numpy.arange(3, 23),
        numpy.arange(2, 22),
        numpy.arange(0, 21),
    ]

    good = []
    for (rvec, tvec), lsub, rsub in zip(POSES, left_subsets, right_subsets):
        rvec_arr = numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1)
        tvec_l = numpy.asarray(tvec, dtype=numpy.float64).reshape(3, 1)
        tvec_r = tvec_l + T_STEREO_TRUE

        l_pts, _ = cv2.fisheye.projectPoints(
            obj_all[lsub].reshape(-1, 1, 3), rvec_arr, tvec_l, K_TRUE, D_FISHEYE_TRUE
        )
        r_pts, _ = cv2.fisheye.projectPoints(
            obj_all[rsub].reshape(-1, 1, 3), rvec_arr, tvec_r, K_TRUE, D_FISHEYE_TRUE
        )
        good.append((
            l_pts.astype(numpy.float32),
            r_pts.astype(numpy.float32),
            lsub.astype(numpy.int32).reshape(-1, 1),
            rsub.astype(numpy.int32).reshape(-1, 1),
            board_info,
        ))

    sc = StereoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    sc.set_cammodel(CAMERA_MODEL.FISHEYE)
    sc.size = IMAGE_SIZE
    sc.l.size = IMAGE_SIZE
    sc.r.size = IMAGE_SIZE
    sc.cal_fromcorners(good)

    assert numpy.linalg.norm(sc.R - numpy.eye(3), ord=numpy.inf) < 1e-3
    assert numpy.linalg.norm(sc.T - T_STEREO_TRUE, ord=numpy.inf) < 1e-3


def test_stereo_charuco_insufficient_common_corners_raises():
    board_info = _make_charuco_board()
    obj_all = board_info.charuco_chessboard_corners().reshape(-1, 3).astype(numpy.float64)

    lsub = numpy.arange(0, 12)
    rsub = numpy.arange(12, 24)
    good = []
    for rvec, tvec in POSES:
        rvec_arr = numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1)
        tvec_l = numpy.asarray(tvec, dtype=numpy.float64).reshape(3, 1)
        tvec_r = tvec_l + T_STEREO_TRUE
        l_pts, _ = cv2.fisheye.projectPoints(
            obj_all[lsub].reshape(-1, 1, 3), rvec_arr, tvec_l, K_TRUE, D_FISHEYE_TRUE
        )
        r_pts, _ = cv2.fisheye.projectPoints(
            obj_all[rsub].reshape(-1, 1, 3), rvec_arr, tvec_r, K_TRUE, D_FISHEYE_TRUE
        )
        good.append((
            l_pts.astype(numpy.float32),
            r_pts.astype(numpy.float32),
            lsub.astype(numpy.int32).reshape(-1, 1),
            rsub.astype(numpy.int32).reshape(-1, 1),
            board_info,
        ))

    sc = StereoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    sc.set_cammodel(CAMERA_MODEL.FISHEYE)
    sc.size = IMAGE_SIZE
    sc.l.size = IMAGE_SIZE
    sc.r.size = IMAGE_SIZE
    with pytest.raises(CalibrationException, match='common ChArUco corners'):
        sc.cal_fromcorners(good)


def test_stereo_pinhole_charuco_partial_views():
    board_info = _make_charuco_board()
    obj_all = board_info.charuco_chessboard_corners().reshape(-1, 3).astype(numpy.float64)
    d_zero = numpy.zeros((5, 1), dtype=numpy.float64)

    left_subsets = [
        numpy.arange(0, 24),
        numpy.arange(0, 20),
        numpy.arange(2, 24),
        numpy.arange(0, 22),
        numpy.arange(4, 24),
        numpy.arange(1, 21),
    ]
    right_subsets = [
        numpy.arange(0, 24),
        numpy.arange(4, 24),
        numpy.arange(0, 20),
        numpy.arange(2, 24),
        numpy.arange(0, 20),
        numpy.arange(3, 23),
    ]

    good = []
    for (rvec, tvec), lsub, rsub in zip(POSES[:6], left_subsets, right_subsets):
        rvec_arr = numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1)
        tvec_l = numpy.asarray(tvec, dtype=numpy.float64).reshape(3, 1)
        tvec_r = tvec_l + T_STEREO_TRUE
        l_pts, _ = cv2.projectPoints(
            obj_all[lsub].reshape(-1, 1, 3), rvec_arr, tvec_l, K_TRUE, d_zero
        )
        r_pts, _ = cv2.projectPoints(
            obj_all[rsub].reshape(-1, 1, 3), rvec_arr, tvec_r, K_TRUE, d_zero
        )
        good.append((
            l_pts.astype(numpy.float32),
            r_pts.astype(numpy.float32),
            lsub.astype(numpy.int32).reshape(-1, 1),
            rsub.astype(numpy.int32).reshape(-1, 1),
            board_info,
        ))

    sc = StereoCalibrator([board_info], pattern=Patterns.ChArUco)
    sc.set_cammodel(CAMERA_MODEL.PINHOLE)
    sc.size = IMAGE_SIZE
    sc.l.size = IMAGE_SIZE
    sc.r.size = IMAGE_SIZE
    sc.cal_fromcorners(good)

    assert numpy.linalg.norm(sc.R - numpy.eye(3), ord=numpy.inf) < 1e-3
    assert numpy.linalg.norm(sc.T - T_STEREO_TRUE, ord=numpy.inf) < 1e-3


def test_mono_fisheye_charuco_missing_ids_raises():
    board_info = _make_charuco_board()
    dummy_pts = numpy.zeros((10, 1, 2), dtype=numpy.float32)
    good = [(dummy_pts, None, board_info) for _ in range(4)]

    mc = MonoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    mc.set_cammodel(CAMERA_MODEL.FISHEYE)
    mc.size = IMAGE_SIZE
    with pytest.raises(CalibrationException, match='No valid ChArUco corners'):
        mc.cal_fromcorners(good)


def test_stereo_fisheye_charuco_7x7_downsampling_and_collinear_view():
    board_info = ChessboardInfo('charuco', 7, 7, 0.04, 0.03, '4x4_50')
    obj_all = board_info.charuco_chessboard_corners().reshape(-1, 3).astype(numpy.float64)
    assert obj_all.shape[0] == 36

    # On a 7x7 ChArUco board (6x6 corners), uniform index downsampling from 36 to 6
    # would select the collinear main diagonal [0, 7, 14, 21, 28, 35]. Also include a
    # single-row collinear overlap view and a None-ID view that must be skipped cleanly.
    full_ids = numpy.arange(36, dtype=numpy.int32)
    small_non_collinear = numpy.array([0, 2, 5, 12, 18, 35], dtype=numpy.int32)
    collinear_row = numpy.arange(0, 6, dtype=numpy.int32)

    good = []
    for idx, (rvec, tvec) in enumerate(POSES):
        rvec_arr = numpy.asarray(rvec, dtype=numpy.float64).reshape(3, 1)
        tvec_l = numpy.asarray(tvec, dtype=numpy.float64).reshape(3, 1)
        tvec_r = tvec_l + T_STEREO_TRUE

        sub = small_non_collinear if idx == 0 else full_ids
        l_pts, _ = cv2.fisheye.projectPoints(
            obj_all[sub].reshape(-1, 1, 3), rvec_arr, tvec_l, K_TRUE, D_FISHEYE_TRUE
        )
        r_pts, _ = cv2.fisheye.projectPoints(
            obj_all[sub].reshape(-1, 1, 3), rvec_arr, tvec_r, K_TRUE, D_FISHEYE_TRUE
        )
        good.append((
            l_pts.astype(numpy.float32),
            r_pts.astype(numpy.float32),
            sub.reshape(-1, 1),
            sub.reshape(-1, 1),
            board_info,
        ))

    rvec0 = numpy.asarray(POSES[0][0], dtype=numpy.float64).reshape(3, 1)
    tvec0_l = numpy.asarray(POSES[0][1], dtype=numpy.float64).reshape(3, 1)
    tvec0_r = tvec0_l + T_STEREO_TRUE
    # Both views individually collinear (skipped by mono and stereo)
    col_l, _ = cv2.fisheye.projectPoints(
        obj_all[collinear_row].reshape(-1, 1, 3), rvec0, tvec0_l, K_TRUE, D_FISHEYE_TRUE
    )
    col_r, _ = cv2.fisheye.projectPoints(
        obj_all[collinear_row].reshape(-1, 1, 3), rvec0, tvec0_r, K_TRUE, D_FISHEYE_TRUE
    )
    good.append((
        col_l.astype(numpy.float32),
        col_r.astype(numpy.float32),
        collinear_row.reshape(-1, 1),
        collinear_row.reshape(-1, 1),
        board_info,
    ))
    # Individually non-collinear left (rows 0-1) and right (rows 0, 2) with collinear overlap
    l_overlap_ids = numpy.arange(0, 12, dtype=numpy.int32)
    r_overlap_ids = numpy.concatenate(
        [numpy.arange(0, 6, dtype=numpy.int32), numpy.arange(12, 18, dtype=numpy.int32)]
    )
    ov_l, _ = cv2.fisheye.projectPoints(
        obj_all[l_overlap_ids].reshape(-1, 1, 3), rvec0, tvec0_l, K_TRUE, D_FISHEYE_TRUE
    )
    ov_r, _ = cv2.fisheye.projectPoints(
        obj_all[r_overlap_ids].reshape(-1, 1, 3), rvec0, tvec0_r, K_TRUE, D_FISHEYE_TRUE
    )
    good.append((
        ov_l.astype(numpy.float32),
        ov_r.astype(numpy.float32),
        l_overlap_ids.reshape(-1, 1),
        r_overlap_ids.reshape(-1, 1),
        board_info,
    ))
    good.append((
        col_l.astype(numpy.float32),
        col_r.astype(numpy.float32),
        None,
        collinear_row.reshape(-1, 1),
        board_info,
    ))

    sc = StereoCalibrator([board_info], fisheye_flags=_fisheye_flags(), pattern=Patterns.ChArUco)
    sc.set_cammodel(CAMERA_MODEL.FISHEYE)
    sc.size = IMAGE_SIZE
    sc.l.size = IMAGE_SIZE
    sc.r.size = IMAGE_SIZE
    sc.cal_fromcorners(good)

    assert numpy.linalg.norm(sc.R - numpy.eye(3), ord=numpy.inf) < 1e-3
    assert numpy.linalg.norm(sc.T - T_STEREO_TRUE, ord=numpy.inf) < 1e-3
