# Copyright 2026 image_pipeline contributors
# SPDX-License-Identifier: BSD-3-Clause

"""Qt camera selection, parameter editing and calibration progress display."""

from pathlib import Path
import threading

from camera_calibration.interactive_calibrator import InteractiveCalibrationNode, PATTERNS
import cv2
from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QImage, QPixmap
from python_qt_binding.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QLineEdit, QMainWindow, QMessageBox, QProgressBar,
    QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QTableWidget, QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor


class CalibrationWindow(QMainWindow):
    """Edit settings locally, then atomically apply them as ROS parameters."""

    def __init__(self, node):
        super().__init__()
        self.node = node
        self._loading = True
        self._dirty = False
        self._revision = -1
        self._preview_revision = -1
        self._pixmap = None
        self._force_close = False
        self.setWindowTitle('Camera calibration')
        available = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1220, available.width() - 40), min(860, available.height() - 60))
        root = QWidget()
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        title = QLabel('Camera calibration')
        title.setStyleSheet('font-size: 22px; font-weight: bold;')
        layout.addWidget(title)
        layout.addWidget(QLabel('1  Select cameras and board   →   2  Collect views   →   '
                                '3  Calibrate and save'))
        split = QSplitter(Qt.Orientation.Horizontal)
        layout.addWidget(split, 1)
        settings = QWidget()
        settings_layout = QVBoxLayout(settings)
        settings_layout.setContentsMargins(4, 4, 12, 4)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(settings)
        scroll.setMinimumWidth(400)
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.addWidget(scroll, 1)
        split.addWidget(left_panel)

        camera_group = QGroupBox('Camera topics')
        form = QFormLayout(camera_group)
        self.mode = self._combo(['auto', 'mono', 'stereo'])
        self.mode.setToolTip(
            'Auto uses the first incoming single image or synchronized stereo pair.')
        form.addRow('Mode', self.mode)
        self.topics = {}
        for key, label in [('image_topic', 'Single camera'), ('left_topic', 'Left camera'),
                           ('right_topic', 'Right camera')]:
            combo = self._combo([], editable=True)
            combo.setMinimumContentsLength(20)
            combo.setToolTip('Select a raw sensor_msgs/Image topic, or type a future topic name.')
            self.topics[key] = combo
            form.addRow(label, combo)
        self.refresh_button = QPushButton('Refresh image topics')
        self.refresh_button.clicked.connect(self.refresh_topics)
        form.addRow(self.refresh_button)
        self.sync = QDoubleSpinBox()
        self.sync.setRange(0, 10)
        self.sync.setDecimals(3)
        self.sync.setSingleStep(0.01)
        self.sync.setSuffix(' s')
        self.sync.setToolTip('0 requires equal stereo timestamps. Example: 0.05 allows 50 ms.')
        self.sync.valueChanged.connect(self._edited)
        form.addRow('Stereo time tolerance', self.sync)
        settings_layout.addWidget(camera_group)

        board_group = QGroupBox('Calibration board')
        board_layout = QVBoxLayout(board_group)
        board_form = QFormLayout()
        self.pattern = self._combo(list(PATTERNS))
        self.pattern.currentTextChanged.connect(self._pattern_changed)
        self.camera_model = self._combo(['pinhole', 'fisheye'])
        board_form.addRow('Pattern', self.pattern)
        board_form.addRow('Lens model', self.camera_model)
        board_layout.addLayout(board_form)
        self.board_hint = QLabel()
        self.board_hint.setWordWrap(True)
        board_layout.addWidget(self.board_hint)
        self.boards = QTableWidget(0, 5)
        self.boards.setHorizontalHeaderLabels(
            ['Columns', 'Rows', 'Square (m)', 'Marker (m)', 'Dictionary'])
        self.boards.setMinimumHeight(120)
        self.boards.setMaximumHeight(220)
        board_layout.addWidget(self.boards)
        board_buttons = QHBoxLayout()
        add_board = QPushButton('Add board')
        add_board.clicked.connect(lambda: self._add_board())
        remove_board = QPushButton('Remove board')
        remove_board.clicked.connect(self._remove_board)
        board_buttons.addWidget(add_board)
        board_buttons.addWidget(remove_board)
        board_layout.addLayout(board_buttons)
        settings_layout.addWidget(board_group)

        output_group = QGroupBox('Save calibration')
        output_layout = QVBoxLayout(output_group)
        self.output_file = QLineEdit()
        self.output_file.textEdited.connect(self._edited)
        output_layout.addWidget(self.output_file)
        browse = QPushButton('Choose archive location…')
        browse.clicked.connect(self.choose_output)
        output_layout.addWidget(browse)
        output_hint = QLabel(
            'The .tar.gz archive contains calibration YAML files and captured images.')
        output_hint.setWordWrap(True)
        output_layout.addWidget(output_hint)
        settings_layout.addWidget(output_group)

        upload_group = QGroupBox('Optional: write calibration to camera')
        upload_group.setCheckable(True)
        upload_group.setChecked(False)
        upload_layout = QVBoxLayout(upload_group)
        upload_fields = QWidget()
        upload_form = QFormLayout(upload_fields)
        self.services = {}
        for key, label in [('camera_info_service', 'Single camera service'),
                           ('left_camera_info_service', 'Left service'),
                           ('right_camera_info_service', 'Right service')]:
            edit = QLineEdit()
            edit.textEdited.connect(self._edited)
            self.services[key] = edit
            upload_form.addRow(label, edit)
        self.commit_button = QPushButton('Commit to camera')
        self.commit_button.clicked.connect(lambda: self._action(self.node.upload_results))
        upload_form.addRow(self.commit_button)
        upload_fields.setVisible(False)
        upload_group.toggled.connect(upload_fields.setVisible)
        upload_layout.addWidget(upload_fields)
        settings_layout.addWidget(upload_group)
        self.apply_button = QPushButton('Apply settings')
        self.apply_button.clicked.connect(self.apply_settings)
        left_layout.addWidget(self.apply_button)
        self.settings_note = QLabel('Settings are synchronized with ROS 2 parameters.')
        self.settings_note.setWordWrap(True)
        left_layout.addWidget(self.settings_note)
        settings_layout.addStretch()
        self.settings_panel = settings

        view = QWidget()
        view_layout = QVBoxLayout(view)
        self.preview = QLabel('Waiting for a camera image…')
        self.preview.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.preview.setMinimumSize(400, 280)
        self.preview.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Ignored)
        self.preview.setStyleSheet('background: #18222d; color: #dbe5ef; border-radius: 6px;')
        view_layout.addWidget(self.preview, 1)
        self.sample_label = QLabel('Samples: 0')
        view_layout.addWidget(self.sample_label)
        coverage_form = QFormLayout()
        self.coverage_bars = {}
        for key, label in [('X', 'Horizontal coverage'), ('Y', 'Vertical coverage'),
                           ('Size', 'Distance coverage'), ('Skew', 'Angle coverage')]:
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setValue(0)
            self.coverage_bars[key] = bar
            coverage_form.addRow(label, bar)
        view_layout.addLayout(coverage_form)
        actions = QHBoxLayout()
        self.reset_button = QPushButton('Reset samples')
        self.reset_button.clicked.connect(self.reset_samples)
        self.calibrate_button = QPushButton('Calibrate')
        self.calibrate_button.clicked.connect(lambda: self._action(self.node.start_calibration))
        self.save_button = QPushButton('Save results')
        self.save_button.clicked.connect(self.save_results)
        for button in (self.reset_button, self.calibrate_button, self.save_button):
            actions.addWidget(button)
        view_layout.addLayout(actions)
        split.addWidget(view)
        split.setSizes([420, 780])

        self.stage_label = QLabel()
        self.stage_label.setTextFormat(Qt.TextFormat.PlainText)
        self.stage_label.setWordWrap(True)
        layout.addWidget(self.stage_label)
        self.progress = QProgressBar()
        layout.addWidget(self.progress)
        self.error_label = QLabel()
        self.error_label.setWordWrap(True)
        self.error_label.setStyleSheet('color: #b33434;')
        self.error_label.setTextFormat(Qt.TextFormat.PlainText)
        layout.addWidget(self.error_label)
        self.mode.currentTextChanged.connect(self._mode_changed)
        self._load_config(node.snapshot())
        self._loading = False
        self.refresh_topics()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_state)
        self.timer.start(100)
        self.topic_timer = QTimer(self)
        self.topic_timer.timeout.connect(self.refresh_topics)
        self.topic_timer.start(2000)
        self.update_state()

    def _combo(self, values, editable=False):
        combo = QComboBox()
        combo.setEditable(editable)
        combo.addItems(values)
        combo.currentTextChanged.connect(self._edited)
        return combo

    def _edited(self, *_):
        if not self._loading:
            self._dirty = True
            self.settings_note.setText(
                'Unsaved settings. Click Apply settings to update ROS parameters.')

    def _pattern_changed(self, *_):
        charuco = self.pattern.currentText() == 'charuco'
        self.boards.setColumnHidden(3, not charuco)
        self.boards.setColumnHidden(4, not charuco)
        hints = {
            'chessboard': (
                'Count INNER corners, not squares; at least 3 in each direction. '
                'Lengths are in meters.'),
            'charuco': (
                'Count squares; at least 6 inner corners are needed. Lengths are in meters.'),
        }
        self.board_hint.setText(hints.get(
            self.pattern.currentText(), 'Count circle centers. Enter center spacing in meters.'))

    def _mode_changed(self, *_):
        mode = self.mode.currentText()
        self.topics['image_topic'].setEnabled(mode != 'stereo')
        self.topics['left_topic'].setEnabled(mode != 'mono')
        self.topics['right_topic'].setEnabled(mode != 'mono')
        self.sync.setEnabled(mode != 'mono')

    def _add_board(self, size='8x6', square=0.025, marker=0.0125, dictionary='4x4_50'):
        row = self.boards.rowCount()
        self.boards.insertRow(row)
        self.boards.setFixedHeight(min(190, 58 + 33 * self.boards.rowCount()))
        columns, rows = map(int, size.split('x'))
        for column, value in enumerate((columns, rows)):
            spin = QSpinBox()
            spin.setRange(2, 100)
            spin.setValue(value)
            spin.valueChanged.connect(self._edited)
            self.boards.setCellWidget(row, column, spin)
        for column, value in ((2, square), (3, marker)):
            spin = QDoubleSpinBox()
            spin.setDecimals(6)
            spin.setRange(0.000001, 100)
            spin.setSingleStep(0.001)
            spin.setValue(value)
            spin.valueChanged.connect(self._edited)
            self.boards.setCellWidget(row, column, spin)
        combo = self._combo(
            ['aruco_orig'] + [f'{n}x{n}_{count}' for n in range(4, 8)
                              for count in (50, 100, 250, 1000)])
        combo.setCurrentText(dictionary)
        self.boards.setCellWidget(row, 4, combo)
        self.boards.resizeColumnsToContents()
        self._edited()

    def _remove_board(self):
        if self.boards.rowCount() > 1:
            row = self.boards.currentRow()
            self.boards.removeRow(row if row >= 0 else self.boards.rowCount() - 1)
            self.boards.setFixedHeight(min(190, 58 + 33 * self.boards.rowCount()))
            self._edited()

    def _load_config(self, state):
        self._loading = True
        config = state['config']
        self.mode.setCurrentText(config['mode'])
        self.pattern.setCurrentText(config['pattern'])
        self.camera_model.setCurrentText(config['camera_model'])
        self.sync.setValue(config['approximate_sync'])
        for name, combo in self.topics.items():
            combo.setCurrentText(config[name])
        for name, edit in self.services.items():
            edit.setText(config[name])
        self.output_file.setText(config['output_file'])
        self.boards.setRowCount(0)
        for index, (size, square) in enumerate(zip(config['board_sizes'], config['square_sizes'])):
            markers, dictionaries = config['marker_sizes'], config['aruco_dicts']
            self._add_board(size, square, markers[index] if index < len(markers) else square / 2,
                            dictionaries[index] if index < len(dictionaries) else '4x4_50')
        self._pattern_changed()
        self._mode_changed()
        self._revision = state['revision']
        self._dirty = False
        self._loading = False
        self.settings_note.setText('Settings are synchronized with ROS 2 parameters.')

    def values(self):
        values = {name: combo.currentText().strip() for name, combo in self.topics.items()}
        values.update({name: edit.text().strip() for name, edit in self.services.items()})
        values.update({
            'mode': self.mode.currentText(), 'pattern': self.pattern.currentText(),
            'camera_model': self.camera_model.currentText(),
            'approximate_sync': self.sync.value(), 'output_file': self.output_file.text().strip(),
            'board_sizes': [], 'square_sizes': [], 'marker_sizes': [], 'aruco_dicts': [],
        })
        for row in range(self.boards.rowCount()):
            cols = self.boards.cellWidget(row, 0).value()
            rows = self.boards.cellWidget(row, 1).value()
            values['board_sizes'].append(f'{cols}x{rows}')
            values['square_sizes'].append(self.boards.cellWidget(row, 2).value())
            values['marker_sizes'].append(self.boards.cellWidget(row, 3).value())
            values['aruco_dicts'].append(self.boards.cellWidget(row, 4).currentText())
        return values

    def apply_settings(self):
        values = self.values()
        state = self.node.snapshot()
        preserved = {'output_file', *self.services}
        resets = any(value != state['config'][key] for key, value in values.items()
                     if key not in preserved)
        if resets and state['samples']:
            if not self._confirm(
                    'Start a new collection?',
                    'Changing cameras or board settings clears captured samples.'):
                return
        try:
            result = self.node.apply_settings(values)
            if not result.successful:
                raise ValueError(result.reason)
        except Exception as exc:
            self.settings_note.setText('Settings rejected: ' + str(exc))
            return
        self._load_config(self.node.snapshot())

    def refresh_topics(self):
        if not rclpy.ok(context=self.node.context):
            return
        topics = self.node.available_topics()
        for combo in self.topics.values():
            selected = combo.currentText()
            choices = sorted(set(topics + [selected]))
            if choices == [combo.itemText(i) for i in range(combo.count())]:
                continue
            combo.blockSignals(True)
            combo.clear()
            combo.addItems(choices)
            combo.setCurrentText(selected)
            combo.blockSignals(False)

    def choose_output(self):
        filename, _ = QFileDialog.getSaveFileName(
            self, 'Save calibration archive', self.output_file.text(),
            'Calibration archive (*.tar.gz)')
        if filename:
            if not filename.endswith('.tar.gz'):
                filename += '.tar.gz'
            self.output_file.setText(filename)
            self._edited()

    def _confirm(self, title, text):
        return QMessageBox.question(self, title, text) == QMessageBox.StandardButton.Yes

    def _action(self, callback):
        try:
            callback()
        except Exception as exc:
            QMessageBox.warning(self, 'Camera calibration', str(exc))

    def reset_samples(self):
        if self._confirm(
                'Reset samples?', 'Discard the collected images and calibration results?'):
            self._action(self.node.reset_samples)

    def save_results(self):
        filename = self.node.snapshot()['config']['output_file']
        overwrite = Path(filename).expanduser().exists()
        if overwrite and not self._confirm('Replace calibration archive?', filename):
            return
        self._action(lambda: self.node.save_results(overwrite=overwrite))

    def update_state(self):
        if not rclpy.ok(context=self.node.context):
            self._force_close = True
            self.close()
            return
        state = self.node.snapshot()
        if state['revision'] != self._revision:
            self._load_config(state)
        self.settings_panel.setEnabled(not state['busy'])
        self.apply_button.setEnabled(self._dirty and not state['busy'])
        self.calibrate_button.setEnabled(
            state['ready'] and not state['busy'] and not self._dirty)
        self.save_button.setEnabled(state['calibrated'] and not state['busy'] and not self._dirty)
        self.commit_button.setEnabled(
            state['calibrated'] and not state['busy'] and not self._dirty)
        self.reset_button.setEnabled(not state['busy'] and state['samples'] > 0)
        self.sample_label.setText(
            f"Samples: {state['samples']}   |   Mode: {state['mode'] or 'waiting'}   |   " +
            ('Working' if state['busy'] else
             'Calibrated' if state['calibrated'] else 'Collecting'))
        quality = state['quality']
        if state['calibrated'] and quality is not None and quality >= 0:
            label = 'Line error' if state['mode'] == 'mono' else 'Epipolar error'
            self.sample_label.setText(
                self.sample_label.text() + f'   |   {label}: {quality:.3f} px')
        for bar in self.coverage_bars.values():
            bar.setValue(0)
        for label, _, _, progress in state['coverage']:
            if label in self.coverage_bars:
                self.coverage_bars[label].setValue(round(progress * 100))
        elapsed = f"   ·   {state['elapsed']:.1f} s elapsed" if state['elapsed'] else ''
        self.stage_label.setText(state['stage'] + elapsed)
        self.error_label.setText(state['error'])
        if state['busy'] and state['total'] is None:
            self.progress.setRange(0, 0)
            self.progress.setFormat('Working…')
        else:
            self.progress.setRange(0, state['total'] or 1)
            self.progress.setValue(state['completed'] or 0)
            self.progress.setFormat('%v / %m' if state['elapsed'] else 'Collecting samples')
        if state['preview_revision'] != self._preview_revision:
            self._preview_revision = state['preview_revision']
            image = state['preview']
            if image is None:
                self._pixmap = None
                self.preview.clear()
                self.preview.setText('Waiting for a camera image…')
            else:
                rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                qt_image = QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.strides[0],
                                  QImage.Format.Format_RGB888).copy()
                self._pixmap = QPixmap.fromImage(qt_image)
                self._resize_preview()

    def _resize_preview(self):
        if self._pixmap:
            self.preview.setPixmap(self._pixmap.scaled(
                self.preview.size(), Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation))

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, 'preview'):
            self._resize_preview()

    def closeEvent(self, event):
        if self.node.snapshot()['busy'] and not self._force_close:
            QMessageBox.information(
                self, 'Operation in progress',
                'Please wait for the current operation to finish. '
                'OpenCV solves cannot be interrupted.')
            event.ignore()
            return
        self.timer.stop()
        self.topic_timer.stop()
        event.accept()


def run_gui(boards, **kwargs):
    """Run Qt in the main thread and ROS communication in a separate executor."""
    application = QApplication.instance() or QApplication([])
    node = InteractiveCalibrationNode(boards, **kwargs)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    ros_thread = threading.Thread(target=spin, daemon=True, name='CalibrationROS')
    window = CalibrationWindow(node)
    ros_thread.start()
    window.show()
    try:
        application.exec()
    finally:
        executor.shutdown(timeout_sec=2)
        ros_thread.join(timeout=2)
        node.destroy_node()
