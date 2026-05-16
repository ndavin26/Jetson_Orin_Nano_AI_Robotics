from jetson_ai_nav_robot.utils import clamp, slew, diff_drive_wheel_speeds


def test_clamp():
    assert clamp(5, 0, 2) == 2
    assert clamp(-1, 0, 2) == 0
    assert clamp(1, 0, 2) == 1


def test_slew():
    assert slew(0, 1, 0.2) == 0.2
    assert slew(1, 0, 0.2) == 0.8
    assert slew(0, 0.1, 0.2) == 0.1


def test_diff_drive():
    left, right = diff_drive_wheel_speeds(1.0, 0.0, 0.2, 0.05)
    assert abs(left - 20.0) < 1e-6
    assert abs(right - 20.0) < 1e-6
