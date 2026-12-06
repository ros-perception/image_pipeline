# Copyright 2026 image_pipeline contributors
# SPDX-License-Identifier: BSD-3-Clause

"""Parameter-driven calibration session, independent of the graphical frontend."""

import math
from pathlib import Path
from queue import Empty, Full, Queue
import re
import threading
import time

from camera_calibration.calibrator import CAMERA_MODEL, ChessboardInfo, Patterns
from camera_calibration.mono_calibrator import MonoCalibrator
from camera_calibration.stereo_calibrator import StereoCalibrator
import cv2
import message_filters
import numpy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from sensor_msgs.srv import SetCameraInfo

PATTERNS = {
    'chessboard': Patterns.Chessboard,
    'circles': Patterns.Circles,
    'acircles': Patterns.ACircles,
    'charuco': Patterns.ChArUco,
}


def boards_from_config(config):
    """Validate a whole parameter transaction before changing an active session."""
    if config['mode'] not in ('auto', 'mono', 'stereo'):
        raise ValueError('mode must be auto, mono or stereo')
    if config['pattern'] not in PATTERNS:
        raise ValueError('Unknown calibration pattern')
    if config['camera_model'] not in ('pinhole', 'fisheye'):
        raise ValueError('camera_model must be pinhole or fisheye')
    if config['pattern'] == 'charuco' and config['camera_model'] == 'fisheye':
        raise ValueError('ChArUco with fisheye is not supported by the calibrator')
    if not math.isfinite(config['approximate_sync']) or config['approximate_sync'] < 0:
        raise ValueError('approximate_sync must be a finite, nonnegative number of seconds')
    if not 1 <= config['queue_size'] <= 100:
        raise ValueError('queue_size must be between 1 and 100')
    if not config['output_file'].strip():
        raise ValueError('Choose a calibration archive filename')
    output = Path(config['output_file']).expanduser()
    if not output.is_absolute() or not output.name.endswith('.tar.gz'):
        raise ValueError('output_file must be an absolute .tar.gz path')
    if output.is_dir():
        raise ValueError('output_file names a directory, not an archive')
    sizes = config['board_sizes']
    squares = config['square_sizes']
    if not sizes or len(sizes) != len(squares):
        raise ValueError('Provide one square size for each board size')
    if config['pattern'] == 'charuco' and (
        len(config['marker_sizes']) != len(sizes) or
        len(config['aruco_dicts']) != len(sizes)
    ):
        raise ValueError('Provide a marker size and dictionary for each ChArUco board')
    boards = []
    for index, (size, square) in enumerate(zip(sizes, squares)):
        match = re.fullmatch(r'(\d+)x(\d+)', size)
        if not match or not all(2 <= int(v) <= 100 for v in match.groups()):
            raise ValueError('Board sizes must be NxM, with dimensions between 2 and 100')
        columns, rows = map(int, match.groups())
        if config['pattern'] == 'chessboard' and min(columns, rows) < 3:
            raise ValueError('A chessboard needs at least three inner corners in each direction')
        if config['pattern'] == 'charuco' and (columns - 1) * (rows - 1) < 6:
            raise ValueError('A ChArUco board needs at least six inner corners')
        if not math.isfinite(square) or square <= 0:
            raise ValueError('Square sizes must be finite positive lengths in meters')
        marker = config['marker_sizes'][index] if config['pattern'] == 'charuco' else 0.0
        dictionary = config['aruco_dicts'][index] if config['pattern'] == 'charuco' else None
        if config['pattern'] == 'charuco' and (
            not math.isfinite(marker) or not 0 < marker < square
        ):
            raise ValueError('ChArUco marker size must be positive and smaller than its square')
        try:
            board = ChessboardInfo(config['pattern'], columns, rows, square, marker, dictionary)
            if config['pattern'] == 'charuco':
                target = board.charuco_board
                ids = target.getIds() if hasattr(target, 'getIds') else target.ids
                if len(ids) > len(board.aruco_dict.bytesList):
                    raise ValueError('This board requires a dictionary with more markers')
            boards.append(board)
        except (KeyError, cv2.error) as exc:
            raise ValueError('Invalid board or ArUco dictionary: ' + str(dictionary)) from exc
    return boards


class InteractiveCalibrationNode(Node):
    """Own parameters, subscriptions and background jobs for the Qt interface."""

    def __init__(self, boards, *, pattern=Patterns.Chessboard, flags=0, fisheye_flags=0,
                 camera_name='', checkerboard_flags=0, max_chessboard_speed=-1.0,
                 approximate=0.0, queue_size=1, aruco_dicts=None, context=None):
        self._lock = threading.RLock()
        super().__init__('cameracalibrator', context=context)
        self._flags = flags
        self._fisheye_flags = fisheye_flags
        self._checkerboard_flags = checkerboard_flags
        self._max_speed = max_chessboard_speed
        self._config = {}
        self._revision = 0
        self._generation = 0
        self._image_subscriptions = []
        self._filters = []
        self._synchronizer = None
        self._frames = Queue(maxsize=1)
        self._stop = threading.Event()
        self._busy = False
        self._calibrator = None
        self._active_mode = None
        self._preview = None
        self._preview_revision = 0
        self._coverage = []
        self._quality = None
        self._stage = 'Choose a camera topic and move the board through the image.'
        self._completed = 0
        self._total = 1
        self._started = None
        self._finished = None
        self._error = ''
        self._saved_file = ''
        self._job = None
        defaults = {
            'mode': 'auto',
            'image_topic': self.resolve_topic_name('image'),
            'left_topic': self.resolve_topic_name('left'),
            'right_topic': self.resolve_topic_name('right'),
            'board_sizes': [f'{b.n_cols}x{b.n_rows}' for b in boards],
            'square_sizes': [float(b.dim) for b in boards],
            'pattern': next(key for key, value in PATTERNS.items() if value == pattern),
            'marker_sizes': [float(b.marker_size or b.dim / 2) for b in boards],
            'aruco_dicts': aruco_dicts or ['4x4_50' for _ in boards],
            'camera_model': 'pinhole',
            'camera_name': camera_name,
            'approximate_sync': float(approximate),
            'queue_size': queue_size,
            'output_file': str(Path.home() / 'camera_calibration' / 'calibrationdata.tar.gz'),
            'camera_info_service': self.resolve_service_name('camera/set_camera_info'),
            'left_camera_info_service': self.resolve_service_name('left_camera/set_camera_info'),
            'right_camera_info_service': self.resolve_service_name('right_camera/set_camera_info'),
        }
        for key, value in defaults.items():
            self.declare_parameter(
                key, value, ParameterDescriptor(description=key.replace('_', ' ')))
        self._config = {key: self.get_parameter(key).value for key in defaults}
        self._validate_config(self._config)
        self.add_on_set_parameters_callback(self._validate_parameters)
        self.add_post_set_parameters_callback(self._parameters_applied)
        self._reconfigure()
        self._consumer = threading.Thread(
            target=self._consume, daemon=True, name='CalibrationFrames')
        self._consumer.start()

    def set_parameters_atomically(self, parameters):
        """Serialize GUI edits and edits made through the ROS parameter services."""
        with self._lock:
            return super().set_parameters_atomically(parameters)

    def apply_settings(self, values):
        """Apply the GUI's settings through the same ROS API used by external clients."""
        return self.set_parameters_atomically([
            Parameter(name, value=value) for name, value in values.items()])

    def _validate_config(self, config):
        boards_from_config(config)
        for name in ('image_topic', 'left_topic', 'right_topic'):
            if not config[name].strip():
                raise ValueError(name + ' must not be empty')
            self.resolve_topic_name(config[name])
        if config['mode'] != 'mono' and (
            self.resolve_topic_name(config['left_topic']) ==
            self.resolve_topic_name(config['right_topic'])
        ):
            raise ValueError('Left and right cameras must use different image topics')
        for name in ('camera_info_service', 'left_camera_info_service',
                     'right_camera_info_service'):
            self.resolve_service_name(config[name])

    def _validate_parameters(self, parameters):
        candidate = dict(self._config)
        changed = set()
        for parameter in parameters:
            if parameter.name in candidate:
                if parameter.type_ == Parameter.Type.NOT_SET:
                    return SetParametersResult(successful=False, reason='Settings cannot be unset')
                if parameter.type_ != self.get_parameter(parameter.name).type_:
                    return SetParametersResult(
                        successful=False, reason='Incorrect parameter type: ' + parameter.name)
                if candidate[parameter.name] != parameter.value:
                    changed.add(parameter.name)
                candidate[parameter.name] = parameter.value
        if self._busy and changed:
            return SetParametersResult(
                successful=False, reason='Wait for the current calculation or save to finish')
        try:
            self._validate_config(candidate)
        except (ValueError, TypeError, RuntimeError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _parameters_applied(self, parameters):
        changed = set()
        for parameter in parameters:
            if parameter.name in self._config and self._config[parameter.name] != parameter.value:
                self._config[parameter.name] = parameter.value
                changed.add(parameter.name)
        if changed:
            self._revision += 1
        # Destination/service edits must not discard captured images or calibration results.
        if changed - {'output_file', 'camera_info_service', 'left_camera_info_service',
                      'right_camera_info_service'}:
            self._reconfigure()

    def _reconfigure(self):
        self._generation += 1
        generation = self._generation
        for subscription in self._image_subscriptions:
            self.destroy_subscription(subscription)
        self._image_subscriptions = []
        self._filters = []
        self._synchronizer = None
        self._calibrator = None
        self._active_mode = None
        self._preview = None
        self._preview_revision += 1
        self._coverage = []
        self._quality = None
        self._error = ''
        self._saved_file = ''
        self._started = self._finished = None
        self._stage = 'Waiting for images. Start the camera, then refresh the topic list.'
        self._completed, self._total = 0, 1
        config = self._config
        if config['mode'] in ('auto', 'mono'):
            self._image_subscriptions.append(self.create_subscription(
                Image, config['image_topic'],
                lambda msg: self._enqueue(generation, 'mono', msg), qos_profile_sensor_data))
        if config['mode'] in ('auto', 'stereo'):
            self._filters = [message_filters.Subscriber(
                self, Image, config[key], qos_profile=qos_profile_sensor_data)
                for key in ('left_topic', 'right_topic')]
            self._image_subscriptions.extend(subscriber.sub for subscriber in self._filters)
            if config['approximate_sync']:
                self._synchronizer = message_filters.ApproximateTimeSynchronizer(
                    self._filters, max(4, config['queue_size']), config['approximate_sync'])
            else:
                self._synchronizer = message_filters.TimeSynchronizer(
                    self._filters, max(4, config['queue_size']))
            self._synchronizer.registerCallback(
                lambda left, right: self._enqueue(generation, 'stereo', (left, right)))

    def available_topics(self):
        """List only raw sensor_msgs/Image topics; compressed images need a decoder."""
        return sorted(name for name, types in self.get_topic_names_and_types()
                      if 'sensor_msgs/msg/Image' in types and self.count_publishers(name) > 0)

    def _enqueue(self, generation, mode, message):
        if self._stop.is_set():
            return
        try:
            self._frames.put_nowait((generation, mode, message))
        except Full:
            try:
                self._frames.get_nowait()
            except Empty:
                pass
            try:
                self._frames.put_nowait((generation, mode, message))
            except Full:
                pass

    def _new_calibrator(self, mode):
        config = self._config
        cls = MonoCalibrator if mode == 'mono' else StereoCalibrator
        kwargs = {'name': config['camera_name']} if config['camera_name'] else {}
        calibrator = cls(
            boards_from_config(config), flags=self._flags, fisheye_flags=self._fisheye_flags,
            pattern=PATTERNS[config['pattern']], checkerboard_flags=self._checkerboard_flags,
            max_chessboard_speed=self._max_speed, **kwargs)
        calibrator.set_cammodel(
            CAMERA_MODEL.PINHOLE if config['camera_model'] == 'pinhole' else CAMERA_MODEL.FISHEYE)
        return calibrator

    def _consume(self):
        while not self._stop.is_set():
            try:
                generation, mode, message = self._frames.get(timeout=0.1)
            except Empty:
                continue
            with self._lock:
                if generation != self._generation or self._busy:
                    continue
                if self._active_mode and mode != self._active_mode:
                    continue
                try:
                    if self._calibrator is None:
                        self._calibrator = self._new_calibrator(mode)
                        self._active_mode = mode
                    drawable = self._calibrator.handle_msg(message)
                    self._preview = (drawable.scrib if mode == 'mono' else
                                     numpy.hstack((drawable.lscrib, drawable.rscrib)))
                    self._preview_revision += 1
                    self._coverage = drawable.params or []
                    self._quality = (drawable.linear_error if mode == 'mono'
                                     else drawable.epierror)
                    if not self._calibrator.calibrated:
                        self._stage = (
                            'Ready to calibrate.' if self._calibrator.goodenough else
                            'Collecting samples: move and tilt the board across the image.')
                except Exception as exc:
                    self._error = 'Image processing failed: ' + str(exc)

    def snapshot(self):
        """Return a consistent UI snapshot; preview arrays are replaced, never mutated."""
        with self._lock:
            calibrator = self._calibrator
            end = self._finished or time.monotonic()
            return {
                'config': dict(self._config), 'revision': self._revision,
                'preview': self._preview, 'preview_revision': self._preview_revision,
                'coverage': list(self._coverage), 'busy': self._busy,
                'samples': len(calibrator.db) if calibrator else 0,
                'ready': bool(calibrator and calibrator.goodenough),
                'calibrated': bool(calibrator and calibrator.calibrated),
                'mode': self._active_mode, 'stage': self._stage, 'error': self._error,
                'completed': self._completed, 'total': self._total,
                'elapsed': end - self._started if self._started else 0.0,
                'saved_file': self._saved_file,
                'quality': self._quality,
            }

    def _progress(self, stage, completed=None, total=None):
        with self._lock:
            self._stage, self._completed, self._total = stage, completed, total

    def _begin_job(self, stage, target):
        self._busy = True
        self._error = ''
        self._started = time.monotonic()
        self._finished = None
        self._progress(stage)

        def run():
            try:
                target()
            except Exception as exc:
                with self._lock:
                    self._error = str(exc)
                    self._stage = 'Operation failed. Check the message below and retry.'
                    self._completed, self._total = 0, 1
            finally:
                with self._lock:
                    self._busy = False
                    self._finished = time.monotonic()

        self._job = threading.Thread(target=run, daemon=True, name='CalibrationJob')
        self._job.start()

    def start_calibration(self):
        with self._lock:
            if self._busy:
                raise RuntimeError('An operation is already running')
            source = self._calibrator
            if source is None or not source.goodenough or not source.db:
                raise RuntimeError('Collect enough varied board views before calibrating')
            # A separate solver instance preserves samples if OpenCV raises an exception.
            solver = self._new_calibrator(self._active_mode)
            solver.db = list(source.db)
            solver.good_corners = list(source.good_corners)

            def calibrate():
                solver.do_calibration(progress=self._progress)
                with self._lock:
                    self._calibrator = solver
                    self._saved_file = ''

            self._begin_job('Preparing captured samples', calibrate)

    def save_results(self, *, overwrite=False):
        with self._lock:
            if self._busy or not self._calibrator or not self._calibrator.calibrated:
                raise RuntimeError('Finish calibration before saving')
            filename = self._config['output_file']
            if Path(filename).expanduser().exists() and not overwrite:
                raise FileExistsError(filename)
            calibrator = self._calibrator

            def save():
                saved = calibrator.do_save(filename, self._progress, overwrite=overwrite)
                with self._lock:
                    self._saved_file = saved
                    self._progress('Saved ' + saved, 1, 1)

            self._begin_job('Saving calibration archive', save)

    def upload_results(self):
        """Keep COMMIT available, but never require camera services to open the GUI."""
        with self._lock:
            if self._busy or not self._calibrator or not self._calibrator.calibrated:
                raise RuntimeError('Finish calibration before uploading')
            if self._calibrator.is_mono:
                names = [self._config['camera_info_service']]
                messages = [self._calibrator.as_message()]
            else:
                names = [self._config['left_camera_info_service'],
                         self._config['right_camera_info_service']]
                messages = self._calibrator.as_message()

            def upload():
                for name, message in zip(names, messages):
                    client = self.create_client(SetCameraInfo, name)
                    try:
                        if not client.wait_for_service(timeout_sec=2.0):
                            raise RuntimeError(f'Service unavailable: {name}. Use Save instead.')
                        future = client.call_async(SetCameraInfo.Request(camera_info=message))
                        finished = threading.Event()
                        future.add_done_callback(lambda _: finished.set())
                        if not finished.wait(10.0):
                            raise RuntimeError('Camera service timed out: ' + name)
                        response = future.result()
                        if not response.success:
                            raise RuntimeError(name + ': ' + response.status_message)
                    finally:
                        self.destroy_client(client)
                self._progress('Calibration committed to camera', 1, 1)

            self._begin_job('Sending calibration to camera', upload)

    def reset_samples(self):
        with self._lock:
            if self._busy:
                raise RuntimeError('Wait for the current operation to finish')
            self._reconfigure()

    def destroy_node(self):
        self._stop.set()
        if hasattr(self, '_consumer'):
            self._consumer.join(timeout=2.0)
        return super().destroy_node()
