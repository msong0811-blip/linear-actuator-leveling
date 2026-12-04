import csv, json, math, os, signal, statistics, sys, time
from pathlib import Path
from datetime import datetime, timezone
from collections import deque
from controller import Controller
from calibration import validate_calibration, MAX_STROKE_MM
from pico_actuator import PicoActuator, find_pico_port, DEFAULT_MAX_SPEED_MM_S, VEL_DEADZONE_MM_S

signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit('SIGTERM')))

R = Path(__file__).resolve().parent
pico_lib = R.parent / 'pico_wh_setup/python_lib'
if pico_lib.exists():
    sys.path.insert(0, str(pico_lib))
import serial
from serial.tools import list_ports
import fcntl

lock = (R / 'host.lock').open('a+b')
lock.seek(0)
try:
    fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
except OSError:
    raise SystemExit('Controller already running')
(R / 'host.pid').write_text(str(os.getpid()))
archive = R / ('session_' + datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
archive.mkdir()
for name in ('state.json', 'serial.log', 'trace.csv'):
    if (R / name).exists():
        (R / name).replace(archive / name)
for name in (
    'STOP.request',
    'RESTART.request',
    'CALIBRATE.request',
    'INVALIDATE.request',
    'SPEED.request',
    'PID.request',
    'TARGET.request',
    'FEEDBACK.request',
):
    (R / name).unlink(missing_ok=True)

FW_MAX_SPEED_MM_S = DEFAULT_MAX_SPEED_MM_S  # 35.2 mm/s for 200mm DC linear actuator
user_max_speed_mm_s = (
    json.loads((R / 'speed_config.json').read_text()).get('max_speed_mm_s', 20.0)
    if (R / 'speed_config.json').exists()
    else 20.0
)
user_max_speed_mm_s = max(5.0, min(FW_MAX_SPEED_MM_S, float(user_max_speed_mm_s)))


def clamp_pid(raw, fallback=None):
    base = dict(fallback or {
        'kp': 18.0,
        'ki': 0.0,
        'kd': 1.0,
        'deadband': 0.2,
        'gs_enabled': False,
        'gs_k_ref': 0.18,
        'gs_slope': 0.0,
        'gs_pos_ref': 0.0,
    })
    if not isinstance(raw, dict):
        return base

    def num(key, lo, hi, default, decimals=4):
        v = raw.get(key, default)
        f = float(v)
        if not math.isfinite(f):
            raise ValueError(key)
        return round(max(lo, min(hi, f)), decimals)

    return {
        'kp': num('kp', 0.0, 80.0, base['kp']),
        'ki': num('ki', 0.0, 30.0, base['ki']),
        'kd': num('kd', 0.0, 20.0, base['kd']),
        'deadband': num('deadband', 0.05, 1.0, base['deadband']),
        'gs_enabled': bool(raw.get('gs_enabled', base.get('gs_enabled', False))),
        'gs_k_ref': num('gs_k_ref', 0.05, 0.50, base.get('gs_k_ref', 0.18), decimals=4),
        'gs_slope': num('gs_slope', -0.01, 0.01, base.get('gs_slope', 0.0), decimals=6),
        'gs_pos_ref': num('gs_pos_ref', -180.0, 180.0, base.get('gs_pos_ref', 0.0), decimals=2),
    }


try:
    pid_cfg = clamp_pid(json.loads((R / 'pid_config.json').read_text())) if (R / 'pid_config.json').exists() else clamp_pid({})
except (OSError, ValueError):
    pid_cfg = clamp_pid({})

settings = json.loads((R / 'level_reference.json').read_text()) if (R / 'level_reference.json').exists() else {'roll': 1.87, 'pitch': -1.01}
reference_roll = settings['roll']
reference_pitch = settings['pitch']
target_tilt_deg = 0.0

try:
    imu_cfg = json.loads((R / 'imu_config.json').read_text()) if (R / 'imu_config.json').exists() else {}
except (OSError, ValueError):
    imu_cfg = {}
imu_rotate_180_z = bool(imu_cfg.get('rotate_180_z', True))

ports = list(list_ports.comports())
motor = find_pico_port()
imu = next((p for p in ports if p.vid == 0x10C4 and p.pid == 0xEA60 and p.serial_number == '0001'), None)
if not motor:
    raise SystemExit(f'Device identity missing (pico={bool(motor)}, usb_imu={bool(imu)})')

low_mm = -100.0
high_mm = 100.0

state = {
    'pid': os.getpid(),
    'phase': 'connecting',
    'active_control': False,
    'physical_position_feedback': False,
    'fb_mode': 'auto',
    'imu_source': 'pico_uart1',
    'imu_rotate_180_z': imu_rotate_180_z,
    'limits_mm': [low_mm, high_mm],
    'max_speed_mm_s': round(user_max_speed_mm_s, 1),
    'fw_max_speed_mm_s': round(FW_MAX_SPEED_MM_S, 1),
    'angle_limit_deg': 7,
    'reference_roll': reference_roll,
    'target_tilt_deg': target_tilt_deg,
    'pid_gains': dict(pid_cfg),
    'pid_terms': {'p': 0.0, 'i': 0.0, 'd': 0.0},
    'gs_scale': 1.0,
}

actuator = None
sensor = None
imu_buf = b''
samples = deque(maxlen=1000)
monitor = False
board = None
angles = None
lastimu = 0.0
nextsave = 0.0
rate = 0.0
previous_roll = None
previous_t = None


def log(s):
    with (R / 'serial.log').open('a') as f:
        f.write(datetime.now(timezone.utc).isoformat() + ' ' + s + '\n')


def save():
    state.update(updated_at_utc=datetime.now(timezone.utc).isoformat(), board=board, imu=angles)
    p = R / 'state.pending'
    p.write_text(json.dumps(state, indent=2))
    try:
        p.replace(R / 'state.json')
    except PermissionError:
        pass


def transform_imu(raw_a):
    r, p, y = raw_a
    if not imu_rotate_180_z:
        return [r, p, y]
    y_rot = ((y + 180.0 + 180.0) % 360.0) - 180.0
    return [round(-r, 2), round(-p, 2), round(y_rot, 2)]


def ingest_imu(sample_t, raw_a, source_name):
    global angles, lastimu, rate, previous_roll, previous_t
    a = transform_imu(raw_a)
    if previous_t is not None and sample_t - previous_t >= 0.005:
        dt = sample_t - previous_t
        derivative = (a[0] - previous_roll) / dt
        alpha = dt / (0.06 + dt)
        rate += alpha * (derivative - rate)
        previous_roll = a[0]
        previous_t = sample_t
    elif previous_t is None:
        previous_roll = a[0]
        previous_t = sample_t
    angles = a
    lastimu = sample_t
    state['imu_source'] = source_name
    samples.append((sample_t, a))
    writer.writerow([sample_t, round(actuator.pos_mm, 3) if actuator else '', *a, rate, state['phase']])


def pump_io():
    global imu_buf, board
    now = time.monotonic()
    if (R / 'STOP.request').exists():
        state['pause_requested'] = True

    if actuator is not None:
        actuator.pump()
        board = actuator.get_board_dict()
        state['physical_position_feedback'] = (actuator.fb_source == 'encoder')
        state['fb_mode'] = actuator.fb_mode
        for sample_t, raw_a in actuator.pop_imu_samples():
            ingest_imu(sample_t, raw_a, 'pico_uart1')

    if sensor is not None:
        imu_buf += sensor.read(sensor.in_waiting or 0)
        if len(imu_buf) > 8192:
            raise RuntimeError('IMU receive overflow')
        while b'\n' in imu_buf:
            raw, imu_buf = imu_buf.split(b'\n', 1)
            line = raw.decode(errors='replace').strip()
            if not line.startswith('*'):
                continue
            try:
                a = [float(x) for x in line[1:].split(',')]
            except ValueError:
                continue
            if len(a) != 3 or not all(math.isfinite(x) for x in a):
                continue
            ingest_imu(now, a, 'usb_cp2102')
    return now


def maybe_save(now=None):
    global nextsave
    if now is None:
        now = time.monotonic()
    if now >= nextsave:
        t_io = time.monotonic()
        save()
        trace.flush()
        io_dur = time.monotonic() - t_io
        if io_dur >= 0.04:
            log(f'WARN slow save/flush ({io_dur * 1000:.1f} ms)')
        nextsave = time.monotonic() + 0.05
        return True
    return False


def pump(allow_save=True):
    now = pump_io()

    if allow_save and maybe_save(now):
        now = pump_io()

    if monitor:
        if actuator is None or (state['phase'] not in ('calibration_required', 'homing_ref') and actuator.ref != 1):
            raise RuntimeError('Position/reference fault')
        if actuator.ref == 1 and not (low_mm - 0.5 <= actuator.pos_mm <= high_mm + 0.5):
            raise RuntimeError(f'Position envelope fault: {actuator.pos_mm:.2f} mm outside [{low_mm}, {high_mm}]')
        if now - lastimu > 0.30 or now - actuator.last_stat_t > 0.60:
            raise RuntimeError(
                f'Sensor or motor status stale (imu_age={now - lastimu:.3f}s, stat_age={now - actuator.last_stat_t:.3f}s)'
            )

    time.sleep(0.001)


def until(test, seconds):
    end = time.monotonic() + seconds
    while not test():
        if time.monotonic() > end:
            raise TimeoutError('Response timeout')
        pump()


def dwell(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pump()


def pause(reason):
    global target_tilt_deg
    state.update(phase='pausing', active_control=False, pause_reason=reason)
    if actuator is not None:
        ok = actuator.stop(wait=True, timeout=0.5)
        if not ok:
            log('WARN pause stop timeout')
        if actuator.ref != 1:
            raise RuntimeError('Position reference lost: physical re-reference required')
    target_tilt_deg = 0.0
    if 'control' in globals():
        control.reset()
    state.update(
        phase='paused',
        pause_requested=False,
        requested_velocity_mm_s=0.0,
        target_tilt_deg=0.0,
        pid_terms={'p': 0.0, 'i': 0.0, 'd': 0.0},
    )
    (R / 'STOP.request').unlink(missing_ok=True)
    save()


try:
    trace = (R / 'trace.csv').open('w', newline='')
    writer = csv.writer(trace)
    writer.writerow(['time', 'position_mm', 'roll', 'pitch', 'yaw', 'filtered_roll_rate', 'phase'])

    if imu is not None:
        sensor = serial.Serial()
        sensor.port = imu.device
        sensor.baudrate = 115200
        sensor.timeout = 0
        sensor.dtr = False
        sensor.rts = False
        sensor.open()

    actuator = PicoActuator(
        port=motor.device,
        max_speed=FW_MAX_SPEED_MM_S,
        log_fn=log,
    )
    actuator.connect(timeout=5.0)
    until(lambda: board is not None and angles is not None, 6.0)
    if actuator.ref != 0:
        raise RuntimeError('Unexpected boot reference state')

    monitor = True
    state.update(phase='calibration_required', pause_reason='Power-cycle/startup: calibration required')
    save()

    control = Controller(
        low=low_mm,
        high=high_mm,
        kp=pid_cfg['kp'],
        ki=pid_cfg['ki'],
        kd=pid_cfg['kd'],
        deadband=pid_cfg['deadband'],
        fast_max_speed=min(user_max_speed_mm_s, FW_MAX_SPEED_MM_S),
        gs_enabled=pid_cfg['gs_enabled'],
        gs_k_ref=pid_cfg['gs_k_ref'],
        gs_slope=pid_cfg['gs_slope'],
        gs_pos_ref=pid_cfg['gs_pos_ref'],
    )
    last = time.monotonic()
    last_ctrl_imu_t = 0.0
    start = 0.0
    seen = set()

    while True:
        pump(allow_save=(state['phase'] != 'maintaining'))
        now = time.monotonic()
        tilt_deg = angles[0] - reference_roll
        state['tilt_deg'] = tilt_deg
        state['target_tilt_deg'] = round(target_tilt_deg, 3)
        state['error_deg'] = tilt_deg - target_tilt_deg
        state['filtered_rate_deg_s'] = rate

        if (R / 'INVALIDATE.request').exists():
            if state['phase'] != 'calibration_required':
                pause('Calibration requested')
                state['phase'] = 'calibration_required'
                actuator.clear_reference()
            (R / 'INVALIDATE.request').unlink(missing_ok=True)
            state.update(active_control=False, pause_reason='Calibration required')
            save()

        calibration = R / 'CALIBRATE.request'
        if calibration.exists():
            data = json.loads(calibration.read_text())
            if data['id'] not in seen:
                seen.add(data['id'])
                try:
                    if state['phase'] != 'calibration_required' or actuator.ref != 0:
                        raise ValueError('Enter calibration mode first')
                    if data.get('motor_power_on_confirmed') is not True:
                        raise ValueError('Confirm motor power on')

                    auto_home = bool(data.get('auto_home', 'retraction_mm' not in data or 'extension_mm' not in data))
                    tilt_in = data.get('current_tilt_deg')
                    capture_ref = (tilt_in is not None or data.get('physically_level_confirmed'))

                    if capture_ref:
                        tilt_deg_in = 0.0 if tilt_in is None else float(tilt_in)
                        if not math.isfinite(tilt_deg_in) or not -15.0 <= tilt_deg_in <= 15.0:
                            raise ValueError('Current tilt must be between -15 and +15 deg')
                        state.update(
                            phase='homing_ref',
                            active_control=False,
                            pause_reason=f'1/3: Measuring level reference (current={tilt_deg_in:+.2f} deg)...',
                        )
                        state.pop('calibration_error', None)
                        save()
                        dwell(1.0)
                        if state.get('pause_requested'):
                            raise ValueError('Calibration aborted by operator')
                        selected = [a for t, a in samples if t > time.monotonic() - 0.8]
                        if len(selected) < 40 or max(a[0] for a in selected) - min(a[0] for a in selected) > 0.15:
                            raise ValueError('Chassis not stable for level reference')
                        reference_roll = statistics.mean(a[0] for a in selected) - tilt_deg_in
                        reference_pitch = statistics.mean(a[1] for a in selected)
                        (R / 'level_reference.json').write_text(json.dumps({'roll': reference_roll, 'pitch': reference_pitch}))
                        state['reference_roll'] = reference_roll

                    if not auto_home:
                        retract_v = float(data['retraction_mm'])
                        extend_v = float(data['extension_mm'])
                        new_lo, new_hi = validate_calibration(
                            retract_v,
                            extend_v,
                            data.get('motor_power_on_confirmed'),
                        )
                        low_mm, high_mm = new_lo, new_hi
                        actuator.set_reference(retract_v, extend_v)
                        control.low = low_mm
                        control.high = high_mm
                        target_tilt_deg = 0.0
                        state.update(
                            phase='paused',
                            pause_reason='Calibration complete: press Restart',
                            limits_mm=[round(low_mm, 2), round(high_mm, 2)],
                            reference_roll=reference_roll,
                            tilt_deg=angles[0] - reference_roll,
                            target_tilt_deg=0.0,
                            error_deg=angles[0] - reference_roll,
                            calibration=data,
                        )
                        state.pop('calibration_error', None)
                        save()
                    else:
                        # Step 2/3: Retract to physical minimum end-stop
                        low_mm, high_mm = -205.0, 205.0
                        actuator.set_reference(205.0, 205.0)
                        actuator.homing_stall_allowed = True
                        retract_speed = min(22.0, max(12.0, float(user_max_speed_mm_s)))
                        state.update(
                            phase='homing_retract',
                            active_control=False,
                            pause_reason=f'2/3: Retracting to minimum stop (-{retract_speed:.0f} mm/s)...',
                            requested_velocity_mm_s=-round(retract_speed, 2),
                        )
                        save()
                        log(f'AUTO_HOME retract start speed=-{retract_speed:.1f}')

                        t_home_start = time.monotonic()
                        hist = deque()
                        reached_min = False
                        while True:
                            pump()
                            now = time.monotonic()
                            tilt_cur = angles[0] - reference_roll
                            state.update(
                                tilt_deg=tilt_cur,
                                error_deg=tilt_cur,
                                filtered_rate_deg_s=rate,
                                requested_velocity_mm_s=-round(retract_speed, 2),
                            )
                            if state.get('pause_requested'):
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError('Auto-calibration aborted by operator')
                            if abs(tilt_cur) > 35.0 or abs(angles[1] - reference_pitch) > 25.0:
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError(f'Safety angle limit exceeded during homing ({tilt_cur:+.1f} deg)')

                            actuator.set_velocity(-retract_speed)
                            hist.append((now, actuator.enc_pos_mm, angles[0]))
                            while hist and (now - hist[0][0]) > 0.70:
                                hist.popleft()

                            elapsed_r = now - t_home_start
                            if elapsed_r >= 1.0 and hist and (now - hist[0][0]) >= 0.60:
                                enc_span = max(x[1] for x in hist) - min(x[1] for x in hist)
                                roll_span = max(x[2] for x in hist) - min(x[2] for x in hist)
                                if enc_span < 0.15 and roll_span < 0.20:
                                    reached_min = True
                                    break
                            if elapsed_r >= 14.0:
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError('Auto-homing retract timeout (14s)')

                        actuator.stop(wait=True, timeout=0.5)
                        state['requested_velocity_mm_s'] = 0.0
                        dwell(0.35)
                        if state.get('pause_requested'):
                            raise ValueError('Auto-calibration aborted by operator')
                        log(f'AUTO_HOME min stop reached in {time.monotonic()-t_home_start:.2f}s tilt={angles[0]-reference_roll:+.2f}')

                        # Step 3/3: Zero at minimum stop, extend to level (0 deg) and measure retract margin
                        low_mm, high_mm = 0.0, MAX_STROKE_MM
                        actuator.homing_stall_allowed = False
                        actuator.set_reference(0.0, MAX_STROKE_MM)
                        level_max_v = min(22.0, max(12.0, float(user_max_speed_mm_s)))
                        kp_h = 18.0
                        kd_h = 1.0
                        deadband_h = max(0.20, float(pid_cfg['deadband']))
                        hold_hyst_h = 0.18
                        stop_rate_h = 2.0
                        in_hold_h = False
                        v_cmd = 0.0
                        t_lvl_start = time.monotonic()
                        t_lvl_last = t_lvl_start
                        last_lvl_imu_t = lastimu
                        settled_since = None
                        ext_hist = deque()
                        ext_push_since = None
                        state.update(
                            phase='homing_level',
                            active_control=True,
                            pause_reason='3/3: Leveling to 0 deg & measuring retract margin...',
                            limits_mm=[0.0, round(MAX_STROKE_MM, 1)],
                        )
                        save()
                        log('AUTO_HOME leveling start from 0.0 mm')

                        while True:
                            pump(allow_save=False)
                            now = time.monotonic()
                            if state.get('pause_requested'):
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError('Auto-calibration aborted by operator')
                            new_lvl_imu = lastimu > last_lvl_imu_t
                            if not ((new_lvl_imu and (now - t_lvl_last) >= 0.005) or (now - t_lvl_last) >= 0.015):
                                maybe_save(now)
                                continue
                            now = pump_io()
                            dt_h = min(0.1, now - t_lvl_last)
                            t_lvl_last = now
                            last_lvl_imu_t = lastimu

                            tilt_cur = angles[0] - reference_roll
                            pos_cur = actuator.pos_mm
                            if abs(tilt_cur) > 35.0 or abs(angles[1] - reference_pitch) > 25.0:
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError(f'Safety angle limit exceeded during leveling ({tilt_cur:+.1f} deg)')

                            if in_hold_h:
                                if abs(tilt_cur) > deadband_h + hold_hyst_h:
                                    in_hold_h = False
                            elif abs(tilt_cur) <= deadband_h and abs(rate) <= stop_rate_h:
                                in_hold_h = True

                            if in_hold_h:
                                v_target = 0.0
                                if abs(rate) <= 0.45:
                                    if settled_since is None:
                                        settled_since = now
                                else:
                                    settled_since = None
                            else:
                                settled_since = None
                                v_target = max(-level_max_v, min(level_max_v, -kp_h * tilt_cur - kd_h * rate))

                            # Cannot retract below physical minimum stop (0 mm)
                            if pos_cur <= 0.1 and v_target < 0.0:
                                v_target = 0.0
                                if tilt_cur > deadband_h and abs(rate) <= 0.45:
                                    if settled_since is None:
                                        settled_since = now
                            if pos_cur >= MAX_STROKE_MM - 1.0 and v_target > 0.0:
                                v_target = 0.0
                                if abs(rate) <= 0.45:
                                    if settled_since is None:
                                        settled_since = now

                            # Asymmetric slew: fast brake (300 mm/s^2) on stop/reverse, smooth accel (60 mm/s^2)
                            if v_target == 0.0:
                                v_cmd = 0.0
                            else:
                                slew_rate = 300.0 if (v_target * v_cmd < 0.0 or abs(v_target) < abs(v_cmd)) else 60.0
                                max_dv = slew_rate * dt_h
                                v_cmd += max(-max_dv, min(max_dv, v_target - v_cmd))
                            if abs(v_cmd) < VEL_DEADZONE_MM_S:
                                v_cmd = 0.0

                            actuator.set_velocity(v_cmd)
                            state.update(
                                tilt_deg=tilt_cur,
                                target_tilt_deg=0.0,
                                error_deg=tilt_cur,
                                filtered_rate_deg_s=rate,
                                requested_velocity_mm_s=round(v_cmd, 2),
                                pause_reason=f'3/3: Leveling... measured={pos_cur:.1f} mm, tilt={tilt_cur:+.2f} deg',
                            )

                            # Detect upper mechanical limit stall if pushing upward continuously
                            ext_hist.append((now, actuator.enc_pos_mm, angles[0]))
                            while ext_hist and (now - ext_hist[0][0]) > 0.75:
                                ext_hist.popleft()
                            if v_cmd >= 4.0:
                                if ext_push_since is None:
                                    ext_push_since = now
                                elif (now - ext_push_since) >= 1.0 and ext_hist and (now - ext_hist[0][0]) >= 0.65:
                                    e_span = max(x[1] for x in ext_hist) - min(x[1] for x in ext_hist)
                                    r_span = max(x[2] for x in ext_hist) - min(x[2] for x in ext_hist)
                                    if e_span < 0.15 and r_span < 0.20:
                                        log(f'AUTO_HOME upper stop detected at pos={pos_cur:.1f} mm')
                                        break
                            else:
                                ext_push_since = None

                            if settled_since is not None and (now - settled_since) >= 0.45:
                                break
                            if (now - t_lvl_start) >= 18.0:
                                actuator.stop(wait=True, timeout=0.5)
                                raise ValueError('Auto-homing level timeout (18s)')

                        actuator.stop(wait=True, timeout=0.5)
                        state['requested_velocity_mm_s'] = 0.0
                        dwell(0.25)

                        measured_retract_mm = round(max(0.0, min(MAX_STROKE_MM, actuator.pos_mm)), 1)
                        measured_extend_mm = round(max(0.0, MAX_STROKE_MM - measured_retract_mm), 1)
                        new_lo, new_hi = validate_calibration(measured_retract_mm, measured_extend_mm, True)
                        low_mm, high_mm = new_lo, new_hi
                        actuator.homing_stall_allowed = False
                        actuator.set_reference(measured_retract_mm, measured_extend_mm)

                        cal_record = dict(data)
                        cal_record['auto_home'] = True
                        cal_record['retraction_mm'] = measured_retract_mm
                        cal_record['extension_mm'] = measured_extend_mm
                        cal_record['fb_source'] = actuator.fb_source

                        now = time.monotonic()
                        target_tilt_deg = 0.0
                        control = Controller(
                            low=low_mm,
                            high=high_mm,
                            kp=pid_cfg['kp'],
                            ki=pid_cfg['ki'],
                            kd=pid_cfg['kd'],
                            deadband=pid_cfg['deadband'],
                            fast_max_speed=min(user_max_speed_mm_s, FW_MAX_SPEED_MM_S),
                            gs_enabled=pid_cfg['gs_enabled'],
                            gs_k_ref=pid_cfg['gs_k_ref'],
                            gs_slope=pid_cfg['gs_slope'],
                            gs_pos_ref=pid_cfg['gs_pos_ref'],
                        )
                        tilt_final = angles[0] - reference_roll
                        pitch_final = angles[1] - reference_pitch
                        log(f'AUTO_HOME complete retract={measured_retract_mm} extend={measured_extend_mm} fb={actuator.fb_source} tilt={tilt_final:+.2f}')

                        if abs(tilt_final) <= 5.0 and abs(pitch_final) <= 7.0:
                            last = now
                            last_ctrl_imu_t = lastimu
                            start = now
                            state.update(
                                phase='maintaining',
                                active_control=True,
                                pause_reason='',
                                limits_mm=[round(low_mm, 2), round(high_mm, 2)],
                                reference_roll=reference_roll,
                                tilt_deg=tilt_final,
                                target_tilt_deg=0.0,
                                error_deg=tilt_final,
                                pid_gains=dict(pid_cfg),
                                pid_terms={'p': 0.0, 'i': 0.0, 'd': 0.0},
                                gs_scale=1.0,
                                duration_seconds=600,
                                elapsed_seconds=0,
                                calibration=cal_record,
                            )
                        else:
                            state.update(
                                phase='paused',
                                active_control=False,
                                pause_reason=f'Auto-cal done (retract={measured_retract_mm}mm, extend={measured_extend_mm}mm), outside +/-5 deg',
                                limits_mm=[round(low_mm, 2), round(high_mm, 2)],
                                reference_roll=reference_roll,
                                tilt_deg=tilt_final,
                                target_tilt_deg=0.0,
                                error_deg=tilt_final,
                                calibration=cal_record,
                            )
                        state.pop('calibration_error', None)
                        save()
                except ValueError as e:
                    if actuator is not None:
                        actuator.stop(wait=False)
                        actuator.clear_reference()
                    low_mm, high_mm = -100.0, 100.0
                    state.update(
                        phase='calibration_required',
                        active_control=False,
                        pause_requested=False,
                        requested_velocity_mm_s=0.0,
                        calibration_error=str(e),
                    )
                    (R / 'STOP.request').unlink(missing_ok=True)
                    save()

        request = R / 'RESTART.request'
        if request.exists():
            try:
                token = json.loads(request.read_text())['id']
            except (OSError, ValueError, KeyError):
                token = None
            if token and token not in seen:
                seen.add(token)
                if state['phase'] == 'paused':
                    err_level = angles[0] - reference_roll
                    pos_mm = actuator.pos_mm
                    if abs(err_level) > 7 or abs(angles[1] - reference_pitch) > 7:
                        state['pause_reason'] = 'Outside +/-7 degrees: reposition chassis before restart'
                    elif (pos_mm >= high_mm and err_level < -0.2) or (pos_mm <= low_mm and err_level > 0.2):
                        state['pause_reason'] = 'No travel available in required direction: reposition chassis'
                    else:
                        now = time.monotonic()
                        target_tilt_deg = 0.0
                        control = Controller(
                            low=low_mm,
                            high=high_mm,
                            kp=pid_cfg['kp'],
                            ki=pid_cfg['ki'],
                            kd=pid_cfg['kd'],
                            deadband=pid_cfg['deadband'],
                            fast_max_speed=min(user_max_speed_mm_s, FW_MAX_SPEED_MM_S),
                            gs_enabled=pid_cfg['gs_enabled'],
                            gs_k_ref=pid_cfg['gs_k_ref'],
                            gs_slope=pid_cfg['gs_slope'],
                            gs_pos_ref=pid_cfg['gs_pos_ref'],
                        )
                        last = now
                        last_ctrl_imu_t = lastimu
                        start = now
                        state.update(
                            phase='maintaining',
                            active_control=True,
                            pause_reason='',
                            target_tilt_deg=0.0,
                            pid_gains=dict(pid_cfg),
                            pid_terms={'p': 0.0, 'i': 0.0, 'd': 0.0},
                            gs_scale=1.0,
                            duration_seconds=600,
                            elapsed_seconds=0,
                        )
                save()

        spd_req = R / 'SPEED.request'
        if spd_req.exists():
            try:
                sdata = json.loads(spd_req.read_text())
                user_max_speed_mm_s = max(5.0, min(FW_MAX_SPEED_MM_S, float(sdata['max_speed_mm_s'])))
                (R / 'speed_config.json').write_text(json.dumps({'max_speed_mm_s': user_max_speed_mm_s}))
                control.fast_max_speed = min(user_max_speed_mm_s, FW_MAX_SPEED_MM_S)
                state['max_speed_mm_s'] = round(control.fast_max_speed, 1)
                save()
            except (OSError, ValueError, KeyError):
                pass
            spd_req.unlink(missing_ok=True)

        fb_req = R / 'FEEDBACK.request'
        if fb_req.exists():
            try:
                fdata = json.loads(fb_req.read_text())
                mode_set = actuator.set_feedback_mode(fdata.get('mode', 'auto'))
                state['fb_mode'] = mode_set
                state['physical_position_feedback'] = (actuator.fb_source == 'encoder')
                save()
            except (OSError, ValueError, TypeError, KeyError):
                pass
            fb_req.unlink(missing_ok=True)

        pid_req = R / 'PID.request'
        if pid_req.exists():
            try:
                pdata = json.loads(pid_req.read_text())
                pid_cfg = clamp_pid(pdata, pid_cfg)
                control.kp = pid_cfg['kp']
                control.ki = pid_cfg['ki']
                control.kd = pid_cfg['kd']
                control.deadband = pid_cfg['deadband']
                control.gs_enabled = pid_cfg['gs_enabled']
                control.gs_k_ref = pid_cfg['gs_k_ref']
                control.gs_slope = pid_cfg['gs_slope']
                control.gs_pos_ref = pid_cfg['gs_pos_ref']
                control.in_hold = False
                if pdata.get('reset_i') or pid_cfg['ki'] == 0.0:
                    control.integral = 0.0
                    control.last_i = 0.0
                if pdata.get('save', True):
                    (R / 'pid_config.json').write_text(json.dumps(pid_cfg))
                state['pid_gains'] = dict(pid_cfg)
                save()
            except (OSError, ValueError, TypeError, KeyError):
                pass
            pid_req.unlink(missing_ok=True)

        tgt_req = R / 'TARGET.request'
        if tgt_req.exists():
            try:
                tdata = json.loads(tgt_req.read_text())
                val = float(tdata['target_tilt_deg'])
                if math.isfinite(val):
                    target_tilt_deg = max(-3.5, min(3.5, val))
                    control.in_hold = False
                    state['target_tilt_deg'] = round(target_tilt_deg, 3)
                    save()
            except (OSError, ValueError, TypeError, KeyError):
                pass
            tgt_req.unlink(missing_ok=True)

        if state.get('pause_requested'):
            if state['phase'] == 'calibration_required':
                state['pause_requested'] = False
                (R / 'STOP.request').unlink(missing_ok=True)
            else:
                pause('Operator stop')
            continue

        if state['phase'] != 'maintaining':
            last = now
            last_ctrl_imu_t = lastimu
            continue
        if abs(angles[0] - reference_roll) > 7 or abs(angles[1] - reference_pitch) > 7:
            pause('Angle exceeded +/-7 degrees')
            continue
        if now - start >= 600:
            pause('Ten-minute test complete; restart available')
            continue
        new_imu = lastimu > last_ctrl_imu_t
        elapsed_ctrl = now - last
        if not ((new_imu and elapsed_ctrl >= 0.005) or elapsed_ctrl >= 0.015):
            maybe_save(now)
            continue

        now = pump_io()
        if abs(angles[0] - reference_roll) > 7 or abs(angles[1] - reference_pitch) > 7:
            pause('Angle exceeded +/-7 degrees')
            continue

        dt = now - last
        if dt <= 0.0:
            continue
        sensor_age = max(0.0, now - lastimu)
        if actuator.ref != 1:
            raise RuntimeError('Position reference lost during active control')
        if sensor_age > 0.10:
            if sensor_age > 0.30:
                raise RuntimeError(f'IMU timing fault (sensor_age={sensor_age:.3f}s)')
            log(f'WARN transient IMU age {sensor_age * 1000:.1f} ms (holding 0)')
            actuator.set_velocity(0.0)
            control.speed = 0.0
            last = now
            last_ctrl_imu_t = lastimu
            maybe_save(now)
            continue
        if dt > 0.10:
            if dt > 0.50:
                raise RuntimeError(f'Control loop stall (dt={dt:.3f}s, sensor_age={sensor_age:.3f}s)')
            log(f'WARN control loop jitter dt={dt * 1000:.1f} ms (clamped to 100 ms)')
            dt = 0.10

        last = now
        last_ctrl_imu_t = lastimu
        pos_mm = actuator.pos_mm
        err = (angles[0] - reference_roll) - target_tilt_deg
        v = control.update(err, rate, pos_mm, dt, sensor_age, True)
        state.update(
            tilt_deg=angles[0] - reference_roll,
            target_tilt_deg=round(target_tilt_deg, 3),
            error_deg=err,
            filtered_rate_deg_s=rate,
            requested_velocity_mm_s=round(v, 2),
            pid_terms={'p': round(control.last_p, 2), 'i': round(control.last_i, 2), 'd': round(control.last_d, 2)},
            gs_scale=round(control.last_gs_scale, 3),
            elapsed_seconds=round(now - start, 1),
        )

        if abs(v) < VEL_DEADZONE_MM_S:
            actuator.set_velocity(0.0)
            maybe_save(time.monotonic())
            continue
        if (pos_mm >= high_mm and err < -control.deadband) or (pos_mm <= low_mm and err > control.deadband):
            pause('Travel boundary reached')
            continue
        actuator.set_velocity(v)
        maybe_save(time.monotonic())
except BaseException as e:
    state['stop_reason'] = str(e)
    log('ERROR ' + str(e))
finally:
    if actuator is not None:
        try:
            state['stop_acknowledged'] = actuator.close()
        except Exception as e:
            state['stop_error'] = str(e)
    if sensor and sensor.is_open:
        sensor.close()
    if 'trace' in globals():
        trace.close()
    state.update(phase='closed', active_control=False)
    save()
