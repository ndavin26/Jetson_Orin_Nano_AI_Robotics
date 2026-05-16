import time
from typing import Tuple


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def slew(current: float, target: float, max_delta: float) -> float:
    if target > current + max_delta:
        return current + max_delta
    if target < current - max_delta:
        return current - max_delta
    return target


def monotonic_ns() -> int:
    return time.monotonic_ns()


def safe_float(value: str, default: float = 0.0) -> float:
    try:
        return float(value)
    except Exception:
        return default


def safe_int(value: str, default: int = 0) -> int:
    try:
        return int(value)
    except Exception:
        return default


def diff_drive_wheel_speeds(v: float, omega: float, wheel_base: float, wheel_radius: float) -> Tuple[float, float]:
    left_mps = v - omega * wheel_base * 0.5
    right_mps = v + omega * wheel_base * 0.5
    left_rad_s = left_mps / wheel_radius
    right_rad_s = right_mps / wheel_radius
    return left_rad_s, right_rad_s
