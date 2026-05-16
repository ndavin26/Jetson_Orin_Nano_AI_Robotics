import json
from dataclasses import dataclass, asdict
from typing import Dict, Any


@dataclass
class Detection:
    label: str
    confidence: float
    x: int
    y: int
    w: int
    h: int
    image_w: int
    image_h: int
    stamp_ns: int

    def to_json(self) -> str:
        return json.dumps(asdict(self), separators=(',', ':'))

    @staticmethod
    def from_json(payload: str) -> 'Detection':
        d: Dict[str, Any] = json.loads(payload)
        return Detection(**d)


@dataclass
class TargetState:
    visible: bool
    horizontal_error_px: float
    bbox_height_ratio: float
    confidence: float
    age_sec: float
    stamp_ns: int

    def to_json(self) -> str:
        return json.dumps(asdict(self), separators=(',', ':'))

    @staticmethod
    def from_json(payload: str) -> 'TargetState':
        d: Dict[str, Any] = json.loads(payload)
        return TargetState(**d)


@dataclass

class MotorTelemetry:
    left_ticks: int
    right_ticks: int
    left_rpm: float
    right_rpm: float
    yaw_rate_dps: float
    battery_mv: int
    estop: bool
    stamp_ms: int
