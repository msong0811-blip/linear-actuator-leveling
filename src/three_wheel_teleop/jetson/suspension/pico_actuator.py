"""Raspberry Pi Pico W + Cytron MDD10A + AS5600 linear actuator interface.

Provides real-time mm/s velocity control over USB serial (MicroPython Raw REPL),
with hardware watchdog, 9-clock I2C recovery, soft stroke limits, and selectable
position feedback mode ('auto', 'encoder', 'estimated').
"""
from collections import deque
import math
import time
import serial
from serial.tools import list_ports

PICO_VID = 0x2E8A
PICO_PID = 0x0005
PICO_SERIAL = "e6635c08cb1f652c"

DEFAULT_COUNTS_PER_MM = 7144.5125
DEFAULT_MAX_SPEED_MM_S = 35.2
DEFAULT_MIN_DUTY = 11500
VEL_DEADZONE_MM_S = 0.55

PICO_SUSP_SCRIPT = """
from machine import Pin, I2C, PWM, UART
import sys, select, time

ADDR = 0x36
buf1 = bytearray(1)
buf2 = bytearray(2)
i2c_freq = 400000
i2c_errors = 0
last_i2c_retry = 0

def init_i2c():
    global i2c_freq, i2c_errors, last_i2c_retry
    last_i2c_retry = time.ticks_ms()
    sda = Pin(4, Pin.IN, Pin.PULL_UP)
    scl = Pin(5, Pin.OUT, value=1)
    for _ in range(9):
        if sda.value():
            break
        scl.value(0)
        time.sleep_us(5)
        scl.value(1)
        time.sleep_us(5)
    # Guard: if SDA or SCL stays pulled LOW (e.g. AS5600 unpowered), skip hardware I2C to avoid blocking
    if Pin(4, Pin.IN, Pin.PULL_UP).value() == 0 or Pin(5, Pin.IN, Pin.PULL_UP).value() == 0:
        i2c_errors += 1
        return None
    dev = I2C(0, sda=Pin(4), scl=Pin(5), freq=i2c_freq)
    try:
        dev.readfrom_mem_into(ADDR, 0x0C, buf2)
        return dev
    except Exception:
        i2c_freq = 400000
        try:
            dev = I2C(0, sda=Pin(4), scl=Pin(5), freq=400000)
            dev.readfrom_mem_into(ADDR, 0x0C, buf2)
            return dev
        except Exception:
            i2c_errors += 1
            return None

i2c = init_i2c()

# EBIMU-9DOFV5 on hardware UART1: GP8 (TX -> IMU RX), GP9 (RX <- IMU TX)
imu_uart = UART(1, baudrate=115200, tx=Pin(8), rx=Pin(9), rxbuf=2048)
imu_buf = bytearray()

# CH2 unused pins held LOW
Pin(16, Pin.OUT, value=0)
Pin(17, Pin.OUT, value=0)

dir1 = Pin(15, Pin.OUT, value=0)
pwm1 = PWM(Pin(14))
pwm1.freq(1000)
pwm1.duty_u16(0)

prev_raw = 0

def read_raw():
    global i2c, i2c_errors
    if i2c is None:
        if time.ticks_diff(time.ticks_ms(), last_i2c_retry) >= 1000:
            i2c = init_i2c()
        if i2c is None:
            return prev_raw
    for _ in range(2):
        try:
            i2c.readfrom_mem_into(ADDR, 0x0C, buf2)
            return ((buf2[0] & 0x0F) << 8) | buf2[1]
        except OSError:
            i2c_errors += 1
            i2c = init_i2c()
            if i2c is None:
                return prev_raw
    return prev_raw

def read_diag():
    global i2c, i2c_errors
    if i2c is None:
        return 0, 0
    try:
        i2c.readfrom_mem_into(ADDR, 0x0B, buf1)
        st = buf1[0]
        i2c.readfrom_mem_into(ADDR, 0x1B, buf2)
        mag = ((buf2[0] & 0x0F) << 8) | buf2[1]
        return st, mag
    except OSError:
        i2c_errors += 1
        i2c = init_i2c()
        return 0, 0

raw0 = read_raw()
prev_raw = raw0
turns = 0
counts = 0

def update_enc():
    global prev_raw, turns, counts
    raw = read_raw()
    diff = raw - prev_raw
    if diff < -2048:
        turns += 1
    elif diff > 2048:
        turns -= 1
    prev_raw = raw
    counts = turns * 4096 + (raw - raw0)
    return counts, raw

def pump_imu():
    global imu_buf
    d = imu_uart.read()
    if d:
        imu_buf.extend(d)
        if len(imu_buf) > 2048:
            imu_buf = imu_buf[-1024:]
        while True:
            nl = imu_buf.find(b"\\n")
            if nl < 0:
                break
            raw_ln = bytes(imu_buf[:nl])
            imu_buf = imu_buf[nl + 1:]
            s = raw_ln.strip()
            if s.startswith(b"*"):
                try:
                    print("IMU," + s[1:].decode("ascii"))
                except Exception:
                    pass

poller = select.poll()
poller.register(sys.stdin, select.POLLIN)

counts_per_mm = 7144.5125
max_speed = 35.2
min_duty = 11500
vel_deadzone = 0.55

target_v = 0.0
cur_dir = 1
cur_duty = 0
wd_deadline = time.ticks_add(time.ticks_ms(), 300)

vel_cl = 1
kp_vel = 160.0
ki_vel = 1800.0
vel_i_duty = 0.0
meas_v = 0.0
prev_vel_c = counts
last_vel_t = time.ticks_ms()

def compute_ff_duty(av):
    frac = (av - vel_deadzone) / max(1.0, max_speed - vel_deadzone)
    if frac > 1.0:
        frac = 1.0
    elif frac < 0.0:
        frac = 0.0
    duty = int(min_duty + frac * (65535 - min_duty))
    if duty > 65535:
        duty = 65535
    return duty

def apply_velocity(v, c_now=None):
    global cur_dir, cur_duty, vel_i_duty, meas_v, prev_vel_c, last_vel_t
    av = abs(v)
    if av < vel_deadzone:
        if cur_duty != 0:
            pwm1.duty_u16(0)
            cur_duty = 0
        vel_i_duty = 0.0
        return
    d_sign = 1 if v > 0.0 else -1
    # DIR1=0 -> Extend (+counts), DIR1=1 -> Retract (-counts)
    if d_sign != cur_dir:
        if cur_duty != 0:
            pwm1.duty_u16(0)
            cur_duty = 0
        dir1.value(0 if d_sign > 0 else 1)
        cur_dir = d_sign
        vel_i_duty = 0.0
        meas_v = 0.0
        if c_now is not None:
            prev_vel_c = c_now
        last_vel_t = time.ticks_ms()
        time.sleep_ms(2)
    ff = compute_ff_duty(av)
    if vel_cl and (i2c is not None) and ((st & 0x20) or mag >= 10):
        err_s = av - (meas_v * d_sign)
        duty = int(ff + kp_vel * err_s + vel_i_duty)
        if duty < 0:
            duty = 0
        elif duty > 65535:
            duty = 65535
    else:
        vel_i_duty = 0.0
        duty = ff
    pwm1.duty_u16(duty)
    cur_duty = duty

last_stat = time.ticks_ms()
last_diag = last_stat
st, mag = read_diag()

print("READY,raw0={},st={},mag={},i2c_err={},imu_uart=1,vel_cl=1".format(raw0, st, mag, i2c_errors))
try:
    while True:
        c, raw = update_enc()
        pump_imu()
        now = time.ticks_ms()

        while poller.poll(0):
            line = sys.stdin.readline()
            if not line:
                break
            cmd = line.strip()
            if not cmd:
                continue
            parts = cmd.split(",")
            op = parts[0]
            if op == "VEL" and len(parts) >= 2:
                try:
                    target_v = float(parts[1])
                except ValueError:
                    target_v = 0.0
                wd_deadline = time.ticks_add(now, 300)
                apply_velocity(target_v, c)
            elif op == "VELCL" and len(parts) >= 2:
                vel_cl = 1 if parts[1].strip() == "1" else 0
                if not vel_cl:
                    vel_i_duty = 0.0
                print("VELCL,{}".format(vel_cl))
            elif op == "PING":
                wd_deadline = time.ticks_add(now, 300)
                print("PONG")
            elif op == "STOP":
                target_v = 0.0
                pwm1.duty_u16(0)
                cur_duty = 0
                vel_i_duty = 0.0
                print("STOPPED reason=command")
            elif op == "ZERO":
                raw0 = raw
                turns = 0
                counts = 0
                c = 0
                prev_vel_c = 0
                meas_v = 0.0
                vel_i_duty = 0.0
                last_vel_t = now
                print("ZEROED,counts=0")
            elif op == "CFG" and len(parts) >= 4:
                try:
                    counts_per_mm = float(parts[1])
                    max_speed = max(1.0, float(parts[2]))
                    min_duty = max(0, min(60000, int(float(parts[3]))))
                    print("CFG_OK")
                except ValueError:
                    print("CFG_ERR")
            elif op == "QUIT":
                target_v = 0.0
                pwm1.duty_u16(0)
                cur_duty = 0
                vel_i_duty = 0.0
                print("DONE,QUIT")
                raise SystemExit

        dt_vel_ms = time.ticks_diff(now, last_vel_t)
        if dt_vel_ms >= 10:
            dt_s = dt_vel_ms * 0.001
            if dt_s > 0.05:
                dt_s = 0.05
            raw_v = (c - prev_vel_c) / (counts_per_mm * dt_s)
            prev_vel_c = c
            last_vel_t = now
            meas_v += 0.15 * (raw_v - meas_v)
            if abs(target_v) >= vel_deadzone:
                if vel_cl and (i2c is not None) and ((st & 0x20) or mag >= 10):
                    d_sign = 1 if target_v > 0.0 else -1
                    ff = compute_ff_duty(abs(target_v))
                    err_s = abs(target_v) - (meas_v * d_sign)
                    new_i = vel_i_duty + ki_vel * err_s * dt_s
                    if new_i > 14000.0:
                        new_i = 14000.0
                    elif new_i < -6000.0:
                        new_i = -6000.0
                    raw_out = ff + kp_vel * err_s + new_i
                    if (0.0 <= raw_out <= 65535.0) or (raw_out > 65535.0 and err_s < 0.0) or (raw_out < 0.0 and err_s > 0.0):
                        vel_i_duty = new_i
                    apply_velocity(target_v, c)

        if cur_duty > 0 and time.ticks_diff(wd_deadline, now) <= 0:
            pwm1.duty_u16(0)
            cur_duty = 0
            target_v = 0.0
            vel_i_duty = 0.0
            print("WATCHDOG")

        if time.ticks_diff(now, last_stat) >= 10:
            last_stat = now
            if time.ticks_diff(now, last_diag) >= 200:
                last_diag = now
                st, mag = read_diag()
            print("STAT,{},{},{},{},{},{},{:.2f}".format(c, raw, st, mag, i2c_errors, cur_duty, meas_v))

        time.sleep_ms(1)
finally:
    pwm1.duty_u16(0)
    pwm1.deinit()
    Pin(14, Pin.OUT, value=0)
    Pin(15, Pin.OUT, value=0)
""".strip()


def find_pico_port():
    ports = list(list_ports.comports())
    exact = next(
        (p for p in ports if p.vid == PICO_VID and p.pid == PICO_PID and p.serial_number == PICO_SERIAL),
        None,
    )
    if exact:
        return exact
    any_pico = next((p for p in ports if p.vid == PICO_VID and p.pid == PICO_PID), None)
    return any_pico


class PicoActuator:
    """Host driver for the Pico W + Cytron MDD10A + AS5600 linear actuator."""

    def __init__(
        self,
        port=None,
        counts_per_mm=DEFAULT_COUNTS_PER_MM,
        max_speed=DEFAULT_MAX_SPEED_MM_S,
        min_duty=DEFAULT_MIN_DUTY,
        log_fn=None,
    ):
        self.port_path = port
        self.counts_per_mm = float(counts_per_mm)
        self.max_speed = float(max_speed)
        self.min_duty = int(min_duty)
        self.log_fn = log_fn

        self.ser = None
        self._buf = b""
        self.events = deque(maxlen=150)

        self.ready = False
        self.ref = 0
        self.phase = 0
        self.low_mm = -100.0
        self.high_mm = 100.0

        self.fb_mode = "auto"      # "auto" | "encoder" | "estimated"
        self.fb_source = "estimated"

        self.counts = 0
        self.raw = 0
        self.st = 0
        self.md = False
        self.mag = 0
        self.i2c_err = 0
        self.cur_duty = 0
        self.meas_vel_mm_s = 0.0

        self.enc_pos_mm = 0.0
        self.est_pos_mm = 0.0
        self.pos_mm = 0.0
        self._enc_offset_mm = 0.0

        self.cmd_vel_mm_s = 0.0
        self._last_sent_vel = None
        self._vel_cl_sent = None
        self._last_tx_t = 0.0
        self._last_est_t = time.monotonic()
        self.last_stat_t = 0.0
        self.stat_count = 0

        # IMU pass-through from Pico W hardware UART1 (GP8/GP9)
        self.imu_samples = deque(maxlen=256)
        self.imu_angles = None
        self.last_imu_t = 0.0

        # Auto feedback probing & strict encoder stall guard
        self._probe_est_delta = 0.0
        self._probe_enc_start = 0.0
        self._probe_i2c_err_start = 0
        self._i2c_last_err_t = 0.0
        self._probe_fail_count = 0
        self._enc_wd_t = None
        self._enc_wd_pos = 0.0
        self.homing_stall_allowed = False

    def _log(self, msg):
        if self.log_fn:
            self.log_fn(msg)

    def connect(self, timeout=5.0):
        if not self.port_path:
            dev = find_pico_port()
            if not dev:
                raise RuntimeError("Pico W (2E8A:0005) device missing")
            self.port_path = dev.device

        self.ser = serial.Serial(self.port_path, 115200, timeout=0, write_timeout=0.5)
        # Enter Raw REPL (retry if Pico just finished a soft reboot)
        buf = b""
        entered = False
        for _attempt in range(3):
            self.ser.write(b"\x03\x03")
            time.sleep(0.12)
            self.ser.reset_input_buffer()
            self.ser.write(b"\x01")
            deadline = time.monotonic() + 1.2
            buf = b""
            while time.monotonic() < deadline:
                chunk = self.ser.read(self.ser.in_waiting or 0)
                if chunk:
                    buf += chunk
                    if b"raw REPL" in buf:
                        entered = True
                        break
                time.sleep(0.02)
            if entered:
                break
        if not entered:
            raise RuntimeError(f"Failed to enter Pico Raw REPL (got={buf!r})")

        self.ser.reset_input_buffer()
        self.ser.write(PICO_SUSP_SCRIPT.encode("utf-8"))
        self.ser.write(b"\x04")

        self.ready = False
        self._vel_cl_sent = None
        end = time.monotonic() + timeout
        while not self.ready:
            if time.monotonic() > end:
                raise TimeoutError("Pico actuator READY timeout")
            self.pump()
            time.sleep(0.005)

        self._send_raw(f"CFG,{self.counts_per_mm:.4f},{self.max_speed:.3f},{self.min_duty}")
        self._sync_vel_cl()
        self._last_est_t = time.monotonic()
        self._last_tx_t = self._last_est_t
        self.last_stat_t = self._last_est_t
        return True

    def _send_raw(self, cmd):
        if not self.ser or not self.ser.is_open:
            return
        self.ser.write((cmd + "\n").encode("utf-8"))
        self._last_tx_t = time.monotonic()
        if not cmd.startswith(("VEL,", "PING")):
            self._log("PICO TX " + cmd)

    def _sync_vel_cl(self):
        if not self.ready or not self.ser or not self.ser.is_open:
            return
        want = 0 if (self.homing_stall_allowed or self.fb_mode == "estimated") else 1
        if self._vel_cl_sent != want:
            self._send_raw(f"VELCL,{want}")
            self._vel_cl_sent = want

    def _update_position_estimate(self, now):
        dt = now - self._last_est_t
        self._last_est_t = now
        if dt <= 0.0 or dt > 0.25:
            return

        active_v = self.cmd_vel_mm_s if abs(self.cmd_vel_mm_s) >= VEL_DEADZONE_MM_S else 0.0
        if active_v != 0.0:
            self.est_pos_mm = max(self.low_mm, min(self.high_mm, self.est_pos_mm + active_v * dt))

        if self.fb_mode == "estimated":
            self.fb_source = "estimated"
            self.pos_mm = self.est_pos_mm
            self._enc_wd_t = None
            return

        if self.fb_mode == "encoder":
            self.fb_source = "encoder"
            self.pos_mm = self.enc_pos_mm
            if abs(active_v) >= 2.0 and not self.homing_stall_allowed:
                if self._enc_wd_t is None:
                    self._enc_wd_t = now
                    self._enc_wd_pos = self.enc_pos_mm
                elif now - self._enc_wd_t >= 1.2:
                    if abs(self.enc_pos_mm - self._enc_wd_pos) < 0.25:
                        self.stop(wait=False)
                        raise RuntimeError("AS5600 encoder no motion fault")
                    self._enc_wd_t = now
                    self._enc_wd_pos = self.enc_pos_mm
            else:
                self._enc_wd_t = None
            return

        # fb_mode == "auto"
        self._enc_wd_t = None
        if abs(active_v) >= 1.5 and not self.homing_stall_allowed:
            if abs(self._probe_est_delta) < 1e-6 or (active_v * self._probe_est_delta) < 0.0:
                self._probe_est_delta = 0.0
                self._probe_enc_start = self.enc_pos_mm
                self._probe_i2c_err_start = self.i2c_err
            self._probe_est_delta += active_v * dt
            if abs(self._probe_est_delta) >= 3.0:
                enc_delta = self.enc_pos_mm - self._probe_enc_start
                est_delta = self._probe_est_delta
                ratio = abs(enc_delta) / max(1e-6, abs(est_delta))
                i2c_delta = self.i2c_err - self._probe_i2c_err_start
                mag_ok = (i2c_delta <= 2 and (self.md or self.mag >= 10))
                if self.fb_source != "encoder":
                    enc_ok = mag_ok and abs(enc_delta) >= 0.45 and (enc_delta * est_delta) > 0.0 and 0.18 <= ratio <= 2.8
                    if enc_ok:
                        if abs(self.enc_pos_mm - self.est_pos_mm) <= 1.2:
                            self._enc_offset_mm = 0.0
                        else:
                            self._enc_offset_mm = self.est_pos_mm - self.enc_pos_mm
                        self.fb_source = "encoder"
                        self._probe_fail_count = 0
                        self._log(f"AUTO_FB switched -> encoder (enc_delta={enc_delta:+.2f}, est_delta={est_delta:+.2f})")
                else:
                    enc_ok = mag_ok and abs(enc_delta) >= 0.25 and (enc_delta * est_delta) > 0.0 and 0.12 <= ratio <= 3.0
                    if enc_ok:
                        self._probe_fail_count = 0
                    else:
                        self._probe_fail_count += 1
                        if self._probe_fail_count >= 2 or not mag_ok:
                            self.est_pos_mm = self.pos_mm
                            self.fb_source = "estimated"
                            self._probe_fail_count = 0
                            self._log(
                                f"AUTO_FB fallback -> estimated (enc_delta={enc_delta:+.2f}, est_delta={est_delta:+.2f}, mag={self.mag}, i2c_err={self.i2c_err}, i2c_delta={i2c_delta})"
                            )
                self._probe_est_delta = 0.0
                self._probe_enc_start = self.enc_pos_mm
                self._probe_i2c_err_start = self.i2c_err
        elif abs(active_v) < VEL_DEADZONE_MM_S or self.homing_stall_allowed:
            if abs(self._probe_est_delta) < 3.0 or self.homing_stall_allowed:
                self._probe_est_delta = 0.0
                self._probe_enc_start = self.enc_pos_mm
                self._probe_i2c_err_start = self.i2c_err
                self._probe_fail_count = 0

        if self.fb_source == "encoder":
            self.pos_mm = self.enc_pos_mm + self._enc_offset_mm
        else:
            self.pos_mm = self.est_pos_mm

    def pump(self):
        if not self.ser or not self.ser.is_open:
            return
        now = time.monotonic()
        waiting = self.ser.in_waiting or 0
        if waiting:
            self._buf += self.ser.read(waiting)
            if len(self._buf) > 16384:
                raise RuntimeError("Pico serial receive overflow")
        while b"\n" in self._buf:
            raw_ln, self._buf = self._buf.split(b"\n", 1)
            line = raw_ln.decode("utf-8", errors="replace").strip()
            if line.startswith("OK"):
                line = line[2:].strip()
            if not line:
                continue
            if line.startswith("IMU,"):
                parts = line[4:].split(",")
                if len(parts) == 3:
                    try:
                        ang = [float(parts[0]), float(parts[1]), float(parts[2])]
                        if all(math.isfinite(x) for x in ang):
                            self.imu_angles = ang
                            self.last_imu_t = now
                            self.imu_samples.append((now, ang))
                    except ValueError:
                        pass
                continue
            if not line.startswith("STAT,"):
                self._log("PICO RX " + line)
            self.events.append(line)

            if line.startswith("READY"):
                self.ready = True
            elif line.startswith("STAT,"):
                parts = line.split(",")
                if len(parts) >= 7:
                    try:
                        counts = int(parts[1])
                        raw = int(parts[2])
                        st = int(parts[3])
                        mag = int(parts[4])
                        i2c_err = int(parts[5])
                        cur_duty = int(parts[6])
                        meas_v = float(parts[7]) if len(parts) >= 8 else 0.0
                        if i2c_err > self.i2c_err:
                            self._i2c_last_err_t = now
                        self.counts = counts
                        self.raw = raw
                        self.st = st
                        self.mag = mag
                        self.i2c_err = i2c_err
                        self.cur_duty = cur_duty
                        self.meas_vel_mm_s = meas_v
                        self.md = bool(self.st & 0x20)
                        self.enc_pos_mm = self.counts / self.counts_per_mm
                        self.phase = 1 if self.cur_duty > 0 else 0
                        self.last_stat_t = now
                        self.stat_count += 1
                    except ValueError:
                        pass
            elif line.startswith("WATCHDOG"):
                self.cmd_vel_mm_s = 0.0
                self.cur_duty = 0
                self.meas_vel_mm_s = 0.0
                self.phase = 0

        self._update_position_estimate(now)
        self._sync_vel_cl()

        # Keep Pico watchdog fed cleanly while active
        if self.ready and (now - self._last_tx_t) >= 0.10:
            if abs(self.cmd_vel_mm_s) >= VEL_DEADZONE_MM_S:
                self._send_raw(f"VEL,{self.cmd_vel_mm_s:.3f}")
            else:
                self._send_raw("PING")

    def pop_imu_samples(self):
        if not self.imu_samples:
            return []
        out = list(self.imu_samples)
        self.imu_samples.clear()
        return out

    def set_velocity(self, v_mm_s):
        v = float(v_mm_s)
        if self.ref != 1:
            v = 0.0
        v = max(-self.max_speed, min(self.max_speed, v))
        if (v > 0.0 and self.pos_mm >= self.high_mm) or (v < 0.0 and self.pos_mm <= self.low_mm):
            v = 0.0
        if abs(v) < VEL_DEADZONE_MM_S:
            v = 0.0

        self._sync_vel_cl()
        self.cmd_vel_mm_s = v
        now = time.monotonic()
        changed = self._last_sent_vel is None or abs(v - self._last_sent_vel) >= 0.05 or (v == 0.0 and self._last_sent_vel != 0.0)
        if changed or (now - self._last_tx_t) >= 0.08:
            self._last_sent_vel = v
            self._send_raw(f"VEL,{v:.3f}")

    def stop(self, wait=True, timeout=0.5):
        self.cmd_vel_mm_s = 0.0
        self._last_sent_vel = 0.0
        self._enc_wd_t = None
        if not self.ser or not self.ser.is_open:
            return True
        self.events.clear()
        self._send_raw("STOP")
        if not wait:
            return True
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump()
            if "STOPPED reason=command" in self.events:
                return True
            time.sleep(0.005)
        return False

    def set_reference(self, retract_mm, extend_mm):
        self.low_mm = -float(retract_mm)
        self.high_mm = float(extend_mm)
        self.events.clear()
        self._send_raw("ZERO")
        end = time.monotonic() + 1.0
        zeroed = False
        while time.monotonic() < end:
            self.pump()
            if "ZEROED,counts=0" in self.events:
                zeroed = True
                break
            time.sleep(0.005)
        if not zeroed:
            raise TimeoutError("Pico ZERO timeout")
        self.counts = 0
        self.enc_pos_mm = 0.0
        self.est_pos_mm = 0.0
        self.pos_mm = 0.0
        self.meas_vel_mm_s = 0.0
        self._enc_offset_mm = 0.0
        self._probe_est_delta = 0.0
        self._probe_enc_start = 0.0
        self._probe_fail_count = 0
        self._enc_wd_t = None
        if self.fb_mode == "auto" and (self.md or self.mag >= 10):
            self.fb_source = "encoder"
        self.ref = 1
        self._sync_vel_cl()

    def clear_reference(self):
        self.homing_stall_allowed = False
        self.stop(wait=False)
        self._sync_vel_cl()
        self.ref = 0

    def set_feedback_mode(self, mode):
        m = str(mode).strip().lower()
        if m not in ("auto", "encoder", "estimated"):
            raise ValueError(f"Unsupported feedback mode: {mode}")
        if m == self.fb_mode:
            self._sync_vel_cl()
            return self.fb_mode
        self.fb_mode = m
        self._probe_est_delta = 0.0
        self._probe_enc_start = self.enc_pos_mm
        self._probe_fail_count = 0
        self._enc_wd_t = None
        if m == "estimated":
            self.est_pos_mm = self.pos_mm
            self.fb_source = "estimated"
        elif m == "encoder":
            self._enc_offset_mm = 0.0
            self.fb_source = "encoder"
            self.pos_mm = self.enc_pos_mm
        else:
            # auto: remain bumpless on current source until next motion check
            if self.fb_source == "estimated":
                self.est_pos_mm = self.pos_mm
        self._sync_vel_cl()
        return self.fb_mode

    def get_board_dict(self):
        return {
            "ref": self.ref,
            "phase": self.phase,
            "pos_mm": round(self.pos_mm, 3),
            "pos": int(round(self.pos_mm * 160.0)),
            "target": int(round(self.pos_mm * 160.0)),
            "pulses": int(self.counts),
            "enc_pos_mm": round(self.enc_pos_mm, 3),
            "est_pos_mm": round(self.est_pos_mm, 3),
            "meas_vel_mm_s": round(self.meas_vel_mm_s, 2),
            "vel_cl": bool(
                self._vel_cl_sent == 1
                and (self.md or self.mag >= 10)
                and (self._i2c_last_err_t == 0.0 or (time.monotonic() - self._i2c_last_err_t) > 0.5)
            ),
            "fb_mode": self.fb_mode,
            "fb_source": self.fb_source,
            "md": bool(self.md),
            "mag": int(self.mag),
            "i2c_err": int(self.i2c_err),
            "pwm_pct": round(self.cur_duty * 100.0 / 65535.0, 1),
            "limits_mm": [round(self.low_mm, 2), round(self.high_mm, 2)],
        }

    def close(self):
        ack = False
        if self.ser and self.ser.is_open:
            try:
                ack = self.stop(wait=True, timeout=0.5)
                self.ser.write(b"QUIT\n")
                time.sleep(0.05)
                self.ser.write(b"\x03\x03\x02")
                time.sleep(0.05)
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
        return ack
