# Copyright 2026 jjhollad
# SPDX-License-Identifier: Apache-2.0
"""Qt presentation and sensor subscription for live gravity inclination."""

import time
from PyQt5.QtCore import QPointF, QTimer, Qt
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import QGridLayout, QLabel, QVBoxLayout, QWidget
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from robot_run_manager.camera_level import IMU_TOPIC, LevelEstimate


class Bubble(QWidget):
    """Display signed tilt on a five-degree circular scale."""

    def __init__(self):
        super().__init__()
        self.reading = None
        self.setMinimumSize(280, 250)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        center = QPointF(self.width() / 2, self.height() / 2)
        radius = min(self.width(), self.height()) * .38
        painter.setPen(QPen(QColor('#cbd5e1'), 1))
        for degrees in (1, 2, 5):
            r = radius * degrees / 5
            painter.drawEllipse(center, r, r)
            painter.drawText(QPointF(center.x() + r + 3, center.y() - 4), f'{degrees}°')
        painter.drawLine(QPointF(center.x() - radius, center.y()),
                         QPointF(center.x() + radius, center.y()))
        painter.drawLine(QPointF(center.x(), center.y() - radius),
                         QPointF(center.x(), center.y() + radius))
        if self.reading is not None:
            x, y = self.reading['side_deg'], self.reading['forward_deg']
            scale = min(1., 5 / max(.0001, (x*x+y*y)**.5))
            dot = center + QPointF(radius*x*scale/5, radius*y*scale/5)
            painter.setBrush(QColor('#2563eb'))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(dot, 10, 10)


class CameraLevelWidget(QWidget):
    """Show fresh stationary IMU tilt; never publish robot commands."""

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.estimate = LevelEstimate()
        layout = QVBoxLayout(self)
        title = QLabel('Camera level')
        title.setStyleSheet('font-size: 28px; font-weight: bold;')
        title.setAlignment(Qt.AlignCenter)
        layout.addWidget(title)
        self.total = QLabel('—')
        self.total.setAlignment(Qt.AlignCenter)
        self.total.setStyleSheet('font-size: 58px; font-weight: bold; color: #2563eb;')
        layout.addWidget(self.total)
        subtitle = QLabel('inclination from level')
        subtitle.setAlignment(Qt.AlignCenter)
        layout.addWidget(subtitle)
        self.bubble = Bubble()
        layout.addWidget(self.bubble, 1)
        axes = QGridLayout()
        self.forward = QLabel('—')
        self.side = QLabel('—')
        for column, (name, value) in enumerate((('Forward / backward', self.forward), ('Side tilt', self.side))):
            label = QLabel(name)
            label.setAlignment(Qt.AlignCenter)
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet('font-size: 30px; font-weight: bold;')
            axes.addWidget(label, 0, column)
            axes.addWidget(value, 1, column)
        layout.addLayout(axes)
        self.status = QLabel('Waiting for camera IMU')
        self.status.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.status)
        self.source_status = QLabel(f'Observing {IMU_TOPIC}')
        self.source_status.setWordWrap(True)
        self.source_status.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.source_status)
        note = QLabel('Adjust toward 0° on both axes, then hold still. Forward + means nose down.\n'
                      'Gravity estimate only; camera yaw, mounting position and IMU bias are not calibrated here.')
        note.setWordWrap(True)
        note.setAlignment(Qt.AlignCenter)
        layout.addWidget(note)
        self.subscription = node.create_subscription(
            Imu, IMU_TOPIC, self.on_imu, qos_profile_sensor_data)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def on_imu(self, message):
        if message.linear_acceleration_covariance[0] == -1:
            self.estimate.reject('Camera reports acceleration unavailable')
            return
        self.estimate.add(
            (message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z),
            (message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z),
            message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            self.node.get_clock().now().nanoseconds * 1e-9, time.monotonic(), message.header.frame_id)

    def refresh(self):
        reading = self.estimate.snapshot(time.monotonic())
        self.status.setText(reading['status'])
        valid = reading['valid']
        self.total.setText(f"{reading['total_deg']:.2f}°" if valid else '—')
        self.forward.setText(f"{reading['forward_deg']:+.2f}°" if valid else '—')
        self.side.setText(f"{reading['side_deg']:+.2f}°" if valid else '—')
        self.bubble.reading = reading if valid else None
        self.bubble.update()
