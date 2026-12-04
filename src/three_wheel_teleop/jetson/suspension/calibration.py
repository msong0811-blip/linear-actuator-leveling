import math

MAX_STROKE_MM = 200.0


def validate_calibration(retract, extend, powered):
    if powered is not True:
        raise ValueError("Confirm motor power on")
    retract = float(retract)
    extend = float(extend)
    if not all(math.isfinite(v) and 0.0 <= v <= MAX_STROKE_MM for v in (retract, extend)):
        raise ValueError(f"Retract/extend margins must be between 0 and {MAX_STROKE_MM:.0f} mm")
    total = retract + extend
    if total < 1.0 or total > MAX_STROKE_MM + 0.5:
        raise ValueError(f"Safe travel sum must be between 1 and {MAX_STROKE_MM:.0f} mm")
    return -retract, extend


def confirmed_position(retract, extend, powered):
    validate_calibration(retract, extend, powered)
    return 0


if __name__ == "__main__":
    assert validate_calibration(100.0, 100.0, True) == (-100.0, 100.0)
    assert validate_calibration(45.0, 25.0, True) == (-45.0, 25.0)
    assert confirmed_position(100.0, 100.0, True) == 0
    for args in ((100.0, 100.0, False), (-1, 100, True), (120, 90, True), (0, 0, True), (float("nan"), 100, True)):
        try:
            validate_calibration(*args)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Invalid calibration accepted: {args}")
    print("PASS: 200mm DC actuator calibration bounds, power confirmation, invalid distances")
