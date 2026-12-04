"""Typed string enums replacing raw literal states across vision, control, and serial modules."""

from __future__ import annotations

from enum import StrEnum


class RobotMode(StrEnum):
    """Finite-state machine operating modes for line following and recovery."""

    GO = "GO"
    RECENTRE = "RECENTRE"
    RECOVER = "RECOVER"


class FaultState(StrEnum):
    """Latched safety and serial communication states reported by Pi and Arduino Uno."""

    OK = "OK"
    OBSTACLE = "FAULT_OBSTACLE"
    SENSOR = "FAULT_SENSOR"
    ESTOP = "FAULT_ESTOP"
    SERIAL_DISCONNECTED = "SERIAL_DISCONNECTED"
    SERIAL_PARSE_ERROR = "SERIAL_PARSE_ERROR"


class DriveAction(StrEnum):
    """Atomic motion primitives dispatched from pure decision logic."""

    STOP = "STOP"
    MOVE = "MOVE"


class PixelFormat(StrEnum):
    """Camera FOURCC pixel capture modes (YUYV for local CPU, MJPG for HTTP streaming)."""

    MJPG = "MJPG"
    YUYV = "YUYV"
