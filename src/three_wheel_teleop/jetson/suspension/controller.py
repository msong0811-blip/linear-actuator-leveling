"""Offline controller core. No serial I/O or hardware activation.

Units: seconds, degrees (nose up positive), millimetres (extension positive).
"""
from dataclasses import dataclass
import math


@dataclass
class Controller:
    low: float = -100.0
    high: float = 100.0
    max_speed: float = 20.0
    acceleration: float = 80.0
    kp: float = 20.0
    ki: float = 0.0
    kd: float = 3.0
    fast_threshold_deg: float = 0.8
    fast_max_speed: float = 35.2
    deadband: float = 0.2
    hold_hysteresis_deg: float = 0.08
    hold_entry_rate_deg_s: float = 1.6
    i_limit_mm_s: float = 10.0
    gs_enabled: bool = False
    gs_k_ref: float = 0.18
    gs_slope: float = 0.0
    gs_pos_ref: float = 0.0
    speed: float = 0.0
    integral: float = 0.0
    in_hold: bool = False
    last_p: float = 0.0
    last_i: float = 0.0
    last_d: float = 0.0
    last_gs_scale: float = 1.0

    def reset(self):
        self.speed = 0.0
        self.integral = 0.0
        self.in_hold = False
        self.last_p = 0.0
        self.last_i = 0.0
        self.last_d = 0.0
        self.last_gs_scale = 1.0

    def compute_gs_scale(self, position):
        if not self.gs_enabled:
            return 1.0
        k_ref = max(0.05, min(0.50, float(self.gs_k_ref)))
        slope = max(-0.01, min(0.01, float(self.gs_slope)))
        pos_ref = max(-180.0, min(180.0, float(self.gs_pos_ref)))
        k_local = k_ref + slope * (float(position) - pos_ref)
        k_local = max(0.45 * k_ref, min(2.2 * k_ref, k_local))
        return max(0.55, min(1.85, k_ref / k_local))

    def update(self, pitch, pitch_rate, position, dt, sensor_age, reference_valid):
        values = (pitch, pitch_rate, position, dt, sensor_age)
        if not all(math.isfinite(v) for v in values):
            self.speed = 0.0
            self.in_hold = False
            raise ValueError('Nonfinite input')
        if not reference_valid or not 0 < dt <= 0.1 or not 0 <= sensor_age <= 0.1:
            self.speed = 0.0
            self.in_hold = False
            raise ValueError('Reference or timing fault')
        if not (self.low - 0.5) <= position <= (self.high + 0.5) or abs(pitch) > 7:
            self.speed = 0.0
            self.in_hold = False
            raise ValueError('Commissioning envelope exceeded')

        fast_spd = max(5.0, float(self.fast_max_speed))
        fast = abs(pitch) > self.fast_threshold_deg
        if fast:
            spd_lim = fast_spd
            accel_up = max(self.acceleration, spd_lim * 5.0)
        else:
            spd_lim = min(self.max_speed, fast_spd)
            accel_up = self.acceleration
        brake_accel = max(250.0, fast_spd * 6.0)

        gs_scale = self.compute_gs_scale(position)
        self.last_gs_scale = gs_scale
        kp = max(0.0, float(self.kp)) * gs_scale
        ki = max(0.0, float(self.ki)) * gs_scale
        kd = max(0.0, float(self.kd)) * gs_scale
        deadband = max(0.01, float(self.deadband))

        if self.in_hold:
            if abs(pitch) > deadband + max(0.0, float(self.hold_hysteresis_deg)):
                self.in_hold = False
        elif abs(pitch) < deadband and abs(pitch_rate) < max(0.2, float(self.hold_entry_rate_deg_s)):
            self.in_hold = True

        if self.in_hold:
            if ki > 0.0:
                self.integral *= max(0.0, 1.0 - 4.0 * dt)
            else:
                self.integral = 0.0
            self.last_p = 0.0
            self.last_i = 0.0
            self.last_d = 0.0
            self.speed = 0.0
            return 0.0

        p_term = -kp * pitch
        d_term = -kd * pitch_rate
        if ki > 0.0:
            max_int = max(0.0, float(self.i_limit_mm_s)) / ki
            blocked_high = pitch < 0.0 and position >= self.high - 0.5
            blocked_low = pitch > 0.0 and position <= self.low + 0.5
            if not (blocked_high or blocked_low):
                unclamped = p_term - ki * self.integral + d_term
                sat_high = unclamped >= spd_lim and pitch < 0.0
                sat_low = unclamped <= -spd_lim and pitch > 0.0
                if not (sat_high or sat_low):
                    self.integral += pitch * dt
            self.integral = max(-max_int, min(max_int, self.integral))
            i_term = -ki * self.integral
        else:
            self.integral = 0.0
            i_term = 0.0

        self.last_p = p_term
        self.last_i = i_term
        self.last_d = d_term
        demand = max(-spd_lim, min(spd_lim, p_term + i_term + d_term))

        if demand == 0.0 or demand * self.speed < 0.0 or abs(demand) < abs(self.speed):
            slew_accel = brake_accel
        else:
            slew_accel = accel_up
        self.speed += max(-slew_accel * dt, min(slew_accel * dt, demand - self.speed))
        margin = self.speed * self.speed / (2.0 * brake_accel) + abs(self.speed) * dt
        if (self.speed > 0.0 and position + margin >= self.high) or (self.speed < 0.0 and position - margin <= self.low):
            self.speed = 0.0
            self.integral = 0.0
        return self.speed


if __name__ == '__main__':
    c = Controller(fast_max_speed=35.2)
    assert c.update(1, 0, -21, 0.02, 0, True) < 0
    c = Controller(fast_max_speed=35.2)
    assert c.update(-1, 0, -21, 0.02, 0, True) > 0
    # Verify boundary stops for both default [-100, 100] and custom [-41.8, 28.2]
    c_def = Controller(fast_max_speed=35.2)
    assert c_def.update(-1, 0, 100.0, 0.02, 0, True) == 0
    assert c_def.update(1, 0, -100.0, 0.02, 0, True) == 0
    c_cust = Controller(low=-41.8, high=28.2, fast_max_speed=35.2)
    assert c_cust.update(-1, 0, 28.2, 0.02, 0, True) == 0
    assert c_cust.update(1, 0, -41.8, 0.02, 0, True) == 0
    c_slow = Controller(fast_max_speed=35.2)
    v_slow = c_slow.update(0.7, 0, -10, 0.02, 0, True)
    assert abs(v_slow - (-1.6)) < 1e-9, v_slow
    c_fast = Controller(fast_max_speed=35.2)
    v_fast = c_fast.update(0.9, 0, -10, 0.02, 0, True)
    assert abs(v_fast - (-3.52)) < 1e-9, v_fast
    # Verify fast braking when crossing 0.8 deg from 35.2 mm/s
    c_brake = Controller(fast_max_speed=35.2, speed=-35.2)
    v_brake = c_brake.update(0.5, -2.0, 0.0, 0.02, 0, True)
    assert abs(v_brake) < 31.0, f"Braking too slow across 0.8 deg: {v_brake}"
    # Verify I-term clamping, deadband bleed, and reset()
    c_pid = Controller(kp=0.0, ki=10.0, kd=0.0, i_limit_mm_s=6.0, fast_max_speed=35.2)
    for _ in range(100):
        c_pid.update(1.0, 0.0, 0.0, 0.02, 0.0, True)
    assert abs(c_pid.last_i - (-6.0)) < 1e-6, c_pid.last_i
    prev_int = abs(c_pid.integral)
    c_pid.update(0.05, 0.0, 0.0, 0.05, 0.0, True)
    assert abs(c_pid.integral) < prev_int
    c_pid.reset()
    assert c_pid.speed == 0.0 and c_pid.integral == 0.0

    # Gain Scheduling verification (including full 200mm stroke pos_ref)
    c_gs = Controller(kp=20.0, gs_enabled=True, gs_k_ref=0.16, gs_slope=0.002, gs_pos_ref=10.0, fast_max_speed=35.2)
    assert abs(c_gs.compute_gs_scale(10.0) - 1.0) < 1e-9
    assert abs(c_gs.compute_gs_scale(20.0) - (0.16 / 0.18)) < 1e-9
    assert abs(c_gs.compute_gs_scale(-10.0) - (0.16 / 0.12)) < 1e-9
    c_gs.update(0.5, 0.0, 20.0, 0.02, 0.0, True)
    assert abs(c_gs.last_gs_scale - (0.16 / 0.18)) < 1e-9

    # Closed-loop plant simulation (K=0.1675 deg/mm, 60ms delay) across PID gains & 15..35.2 mm/s
    for kp, ki, kd in ((20.0, 0.0, 3.0), (20.0, 2.0, 3.0), (30.0, 5.0, 4.0), (15.0, 0.0, 4.0)):
        for spd in (15.0, 25.0, 35.2):
            for init in (-0.75, -0.91, -2.5, 4.0):
                ctrl = Controller(kp=kp, ki=ki, kd=kd, fast_max_speed=spd)
                pos = 0.0
                hist = [0.0] * 3
                max_after = 0.0
                for k in range(300):
                    t = k * 0.02
                    delayed = hist.pop(0)
                    hist.append(pos)
                    err = init + 0.1675 * delayed
                    rate = 0.1675 * ctrl.speed
                    vel = ctrl.update(err, rate, pos, 0.02, 0, True)
                    pos += vel * 0.02
                    if t >= 2.8:
                        max_after = max(max_after, abs(err))
                assert max_after <= 0.25, f"Oscillation pid=({kp},{ki},{kd}) spd={spd} init={init} max={max_after}"

    # Verify hold hysteresis wake-up (0.12 + 0.08 = 0.20 deg)
    c_hold = Controller(kp=28.0, ki=0.0, kd=1.8, deadband=0.12)
    assert c_hold.update(0.05, 0.0, 0.0, 0.01, 0.0, True) == 0.0 and c_hold.in_hold is True
    assert c_hold.update(0.18, 0.0, 0.0, 0.01, 0.0, True) == 0.0 and c_hold.in_hold is True
    assert c_hold.update(0.21, 0.0, 0.0, 0.01, 0.0, True) < 0.0 and c_hold.in_hold is False

    # Asymmetric DC actuator (min_duty jump + 100ms delay + 0.01deg IMU quantization) oscillation-free check (50Hz & 100Hz)
    for step_div, dt_ctrl in ((2, 0.02), (1, 0.01)):
        for kp_dc, kd_dc, db_dc in ((18.0, 1.0, 0.20), (28.0, 1.8, 0.12)):
            for init in (-2.0, -0.8, 1.5, 3.0):
                c_dc = Controller(kp=kp_dc, ki=0.0, kd=kd_dc, deadband=db_dc, fast_max_speed=35.2)
                pos = 0.0
                dbuf = [0.0] * 10
                rate_f = 0.0
                prev_q = round(init, 2)
                late_errs = []
                v_cmd = 0.0
                for k in range(800):
                    dpos = dbuf.pop(0)
                    dbuf.append(pos)
                    q_r = round(init + 0.19 * dpos, 2)
                    deriv = (q_r - prev_q) / 0.01
                    prev_q = q_r
                    rate_f += (0.01 / 0.07) * (deriv - rate_f)
                    if k % step_div == 0:
                        v_cmd = c_dc.update(q_r, rate_f, pos, dt_ctrl, 0.0, True)
                    if abs(v_cmd) < 0.55:
                        vp = 0.0
                    elif v_cmd > 0:
                        vp = 7.0 + (v_cmd - 0.55) * (25.0 - 7.0) / (35.2 - 0.55)
                    else:
                        vp = -(15.0 + (-v_cmd - 0.55) * (35.2 - 15.0) / (35.2 - 0.55))
                    pos += vp * 0.01
                    if k >= 400:
                        late_errs.append(q_r)
                assert max(late_errs) - min(late_errs) <= 0.05, f"DC limit cycle dt={dt_ctrl} kp={kp_dc} init={init}: p2p={max(late_errs)-min(late_errs)}"
    print('Offline checks passed: 200mm bounds + PID + Gain Scheduling + anti-windup + oscillation-free (50Hz/100Hz, 15-35.2 mm/s)')
