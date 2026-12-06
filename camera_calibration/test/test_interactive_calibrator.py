# Copyright 2026 image_pipeline contributors
# SPDX-License-Identifier: BSD-3-Clause

"""Regression tests for parameter transactions, live topics and GUI worker state."""

import os
import tarfile
import threading
import time

from camera_calibration.calibration_gui import CalibrationWindow
from camera_calibration.calibrator import ChessboardInfo
from camera_calibration.interactive_calibrator import InteractiveCalibrationNode
from camera_calibration.mono_calibrator import MonoCalibrator
import cv2
from cv_bridge import CvBridge
import numpy as np
import pytest
from python_qt_binding.QtWidgets import QApplication
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


@pytest.fixture(scope='module')
def app():
    os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
    application = QApplication.instance() or QApplication([])
    yield application


@pytest.fixture
def session(tmp_path):
    context = Context()
    rclpy.init(context=context)
    node = InteractiveCalibrationNode([ChessboardInfo('chessboard', 8, 6, 0.025)], context=context)
    node.apply_settings({'mode': 'mono', 'output_file': str(tmp_path / 'result.tar.gz')})
    driver = Node('calibration_test_driver', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    executor.add_node(driver)
    yield node, driver, executor
    executor.shutdown()
    node.destroy_node()
    driver.destroy_node()
    context.shutdown()


def wait_for(predicate, executor=None, timeout=5, tick=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        if tick:
            tick()
        if executor:
            executor.spin_once(timeout_sec=0.01)
        else:
            time.sleep(0.01)
    assert predicate(), 'Timed out waiting for calibration state'


def seed_samples(node):
    """Provide exact projected board corners for a fast, real OpenCV solve."""
    calibrator = node._new_calibrator('mono')
    board = calibrator._boards[0]
    points = calibrator.mk_object_points([board], True)[0]
    intrinsics = np.array([[520., 0, 320], [0, 515., 240], [0, 0, 1.]])
    for index in range(8):
        rotation = np.array([0.06 * index, -0.08 + 0.025 * index, 0.02 * index])
        translation = np.array([-0.1 + index * 0.008, -0.08, 0.7 + index * 0.03])
        corners, _ = cv2.projectPoints(points, rotation, translation, intrinsics, None)
        calibrator.good_corners.append((corners.astype(np.float32), None, board))
        calibrator.db.append(([0.5, 0.5, 0.5, 0.5], np.zeros((480, 640), np.uint8)))
    calibrator.goodenough = True
    with node._lock:
        node._calibrator = calibrator
        node._active_mode = 'mono'
    return calibrator


def test_invalid_transaction_preserves_session(session):
    node, _, _ = session
    original = seed_samples(node)
    before = node.snapshot()
    result = node.apply_settings({'image_topic': '/new_camera', 'square_sizes': [-0.1]})
    assert not result.successful
    assert node.get_parameter('image_topic').value == before['config']['image_topic']
    assert node.snapshot()['revision'] == before['revision']
    assert node._calibrator is original
    assert node.snapshot()['samples'] == 8


def test_settings_preserve_or_reset_samples(session, tmp_path):
    node, _, _ = session
    original = seed_samples(node)
    result = node.apply_settings({'output_file': str(tmp_path / 'selected.tar.gz')})
    assert result.successful
    assert node._calibrator is original
    generation = node._generation
    result = node.apply_settings({'board_sizes': ['7x5'], 'square_sizes': [0.03]})
    assert result.successful
    assert node.snapshot()['samples'] == 0
    assert node._generation > generation
    node._enqueue(generation, 'mono', Image())
    time.sleep(0.05)
    assert node.snapshot()['error'] == ''
    assert node._calibrator is None


@pytest.mark.parametrize('values', [
    {'board_sizes': ['1x6']}, {'square_sizes': [float('nan')]},
    {'board_sizes': ['2x6']},
    {'image_topic': True}, {'square_sizes': [1]},
    {'mode': 'stereo', 'left_topic': '/same', 'right_topic': '/same'},
    {'image_topic': '/invalid topic'}, {'output_file': '/tmp/result.yaml'},
    {'pattern': 'charuco', 'camera_model': 'fisheye'},
    {'pattern': 'charuco', 'marker_sizes': [1.0]},
    {'pattern': 'charuco', 'board_sizes': ['100x100'], 'aruco_dicts': ['4x4_50']},
])
def test_reject_invalid_settings(session, values):
    node, _, _ = session
    assert not node.apply_settings(values).successful


def test_gui_and_external_ros_parameter_service(app, session, tmp_path):
    node, driver, executor = session
    window = CalibrationWindow(node)
    try:
        window.boards.cellWidget(0, 0).setValue(9)
        window.boards.cellWidget(0, 1).setValue(7)
        window.boards.cellWidget(0, 2).setValue(0.035)
        window.output_file.setText(str(tmp_path / 'gui.tar.gz'))
        window._edited()
        window.update_state()
        window.apply_button.click()
        assert node.get_parameter('board_sizes').value == ['9x7']
        assert node.get_parameter('square_sizes').value == [0.035]
        assert node.get_parameter('output_file').value == str(tmp_path / 'gui.tar.gz')

        client = AsyncParameterClient(driver, node.get_fully_qualified_name())
        assert client.wait_for_services(timeout_sec=3)
        future = client.set_parameters_atomically([
            Parameter('image_topic', value='/external_camera/image_raw')])
        wait_for(future.done, executor)
        assert future.result().result.successful
        window.update_state()
        assert window.topics['image_topic'].currentText() == '/external_camera/image_raw'
    finally:
        window.close()


def test_discovery_and_topic_switch(session):
    node, driver, executor = session
    publishers = {name: driver.create_publisher(Image, name, qos_profile_sensor_data)
                  for name in ('/first_camera/image_raw', '/second_camera/image_raw')}
    wait_for(lambda: all(name in node.available_topics() for name in publishers), executor)
    image = np.full((360, 440), 255, np.uint8)
    for row in range(7):
        for column in range(9):
            if (row + column) % 2 == 0:
                image[40 + row * 40:80 + row * 40,
                      40 + column * 40:80 + column * 40] = 0
    message = CvBridge().cv2_to_imgmsg(image, encoding='mono8')
    first, second = publishers
    assert node.apply_settings({'image_topic': first}).successful
    wait_for(lambda: node.snapshot()['samples'] == 1, executor,
             tick=lambda: publishers[first].publish(message))
    assert node.apply_settings({'image_topic': second}).successful
    assert node.snapshot()['samples'] == 0
    # Old subscriptions must not keep collecting after switching the parameter.
    deadline = time.monotonic() + 0.2
    while time.monotonic() < deadline:
        publishers[first].publish(message)
        executor.spin_once(timeout_sec=0.01)
    assert node.snapshot()['samples'] == 0
    wait_for(lambda: node.snapshot()['samples'] == 1, executor,
             tick=lambda: publishers[second].publish(message))


def test_solver_progress_responsive_gui_and_save(app, session, monkeypatch, tmp_path):
    node, _, _ = session
    seed_samples(node)
    entered, release = threading.Event(), threading.Event()
    stages = []
    original = MonoCalibrator.do_calibration

    def held_solve(calibrator, dump=False, progress=None):
        progress('Solving camera intrinsics (OpenCV)', None, None)
        entered.set()
        assert release.wait(5)

        def report(stage, completed, total):
            stages.append((stage, completed, total))
            progress(stage, completed, total)

        return original(calibrator, dump=dump, progress=report)

    monkeypatch.setattr(MonoCalibrator, 'do_calibration', held_solve)
    window = CalibrationWindow(node)
    window.show()
    try:
        node.start_calibration()
        assert entered.wait(2)
        window.update_state()
        assert window.progress.maximum() == 0
        assert not window.calibrate_button.isEnabled()
        assert not node.apply_settings({'board_sizes': ['9x7']}).successful
        before = node.snapshot()['elapsed']
        deadline = time.monotonic() + 0.15
        while time.monotonic() < deadline:
            app.processEvents()
            time.sleep(0.01)
        assert node.snapshot()['elapsed'] > before
        release.set()
        wait_for(lambda: not node.snapshot()['busy'])
        assert node.snapshot()['error'] == ''
        assert node.snapshot()['calibrated']
        assert any(total is None for _, _, total in stages)
        assert stages[-1] == ('Calibration complete', 1, 1)

        selected = tmp_path / 'nested' / 'calibration.tar.gz'
        assert node.apply_settings({'output_file': str(selected)}).successful
        node.save_results()
        wait_for(lambda: not node.snapshot()['busy'])
        assert node.snapshot()['saved_file'] == str(selected)
        with tarfile.open(selected) as archive:
            assert 'ost.yaml' in archive.getnames()
            assert len([n for n in archive.getnames() if n.endswith('.png')]) == 8
        previous = selected.read_bytes()
        with pytest.raises(FileExistsError):
            node.save_results()
        assert selected.read_bytes() == previous
    finally:
        release.set()
        wait_for(lambda: not node.snapshot()['busy'])
        window.close()


def test_failed_calculation_keeps_samples_and_allows_retry(session, monkeypatch):
    node, _, _ = session
    original_session = seed_samples(node)
    original_method = MonoCalibrator.do_calibration

    def fail(*args, **kwargs):
        raise RuntimeError('Synthetic solver failure')

    monkeypatch.setattr(MonoCalibrator, 'do_calibration', fail)
    node.start_calibration()
    wait_for(lambda: not node.snapshot()['busy'])
    assert node.snapshot()['error'] == 'Synthetic solver failure'
    assert node._calibrator is original_session
    assert node.snapshot()['samples'] == 8
    monkeypatch.setattr(MonoCalibrator, 'do_calibration', original_method)
    node.start_calibration()
    wait_for(lambda: not node.snapshot()['busy'])
    assert node.snapshot()['error'] == ''
    assert node.snapshot()['calibrated']


def test_failed_save_does_not_replace_existing_archive(session, monkeypatch, tmp_path):
    node, _, _ = session
    calibrator = seed_samples(node)
    target = tmp_path / 'existing.tar.gz'
    target.write_bytes(b'original archive')

    def fail(*args, **kwargs):
        raise OSError('Synthetic disk failure')

    monkeypatch.setattr(calibrator, 'do_tarfile_save', fail)
    with pytest.raises(OSError):
        calibrator.do_save(target)
    assert target.read_bytes() == b'original archive'
    assert list(tmp_path.glob('.existing.tar.gz.*')) == []


def test_stereo_calibration_stages(session, monkeypatch):
    node, _, _ = session
    assert node.apply_settings({'mode': 'stereo'}).successful
    calibrator = node._new_calibrator('stereo')
    board = calibrator._boards[0]
    points = calibrator.mk_object_points([board], True)[0]
    intrinsics = np.array([[520., 0, 320], [0, 515., 240], [0, 0, 1.]])
    for index in range(8):
        rotation = np.array([0.06 * index, -0.08 + 0.025 * index, 0.02 * index])
        translation = np.array([-0.1 + index * 0.008, -0.08, 0.7 + index * 0.03])
        left, _ = cv2.projectPoints(points, rotation, translation, intrinsics, None)
        right, _ = cv2.projectPoints(
            points, rotation, translation - [0.08, 0, 0], intrinsics, None)
        calibrator.good_corners.append((
            left.astype(np.float32), right.astype(np.float32), None, None, board))
        blank = np.zeros((480, 640), np.uint8)
        calibrator.db.append(([0.5] * 4, blank, blank))
    calibrator.goodenough = True
    with node._lock:
        node._calibrator = calibrator
        node._active_mode = 'stereo'
    stages = []
    original = node._progress

    def report(stage, completed=None, total=None):
        stages.append(stage)
        original(stage, completed, total)

    monkeypatch.setattr(node, '_progress', report)
    node.start_calibration()
    wait_for(lambda: not node.snapshot()['busy'])
    assert node.snapshot()['error'] == ''
    assert node.snapshot()['calibrated']
    assert any(stage.startswith('Left camera:') for stage in stages)
    assert any(stage.startswith('Right camera:') for stage in stages)
    assert 'Solving stereo extrinsics (OpenCV)' in stages
    assert np.linalg.norm(node._calibrator.T) == pytest.approx(0.08, rel=0.01)


def test_ros_parameter_overrides_at_startup(tmp_path):
    context = Context()
    rclpy.init(context=context, args=[
        '--ros-args', '-p', 'mode:=stereo', '-p', "board_sizes:=['7x5']",
        '-p', 'square_sizes:=[0.03]', '-p', f'output_file:={tmp_path}/startup.tar.gz'])
    node = None
    try:
        node = InteractiveCalibrationNode(
            [ChessboardInfo('chessboard', 8, 6, 0.025)], context=context)
        state = node.snapshot()
        assert state['config']['mode'] == 'stereo'
        assert state['config']['board_sizes'] == ['7x5']
        assert state['config']['square_sizes'] == [0.03]
        assert len(node._image_subscriptions) == 2
    finally:
        if node is not None:
            node.destroy_node()
        context.shutdown()
