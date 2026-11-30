import csv, json, math, os, re, statistics, sys, time
from pathlib import Path
from datetime import datetime, timezone
from collections import deque
from controller import Controller
from calibration import confirmed_position

R = Path(__file__).resolve().parent
sys.path.insert(0, str(R.parent / 'pico_wh_setup/python_lib'))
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
for name in ('STOP.request', 'RESTART.request', 'CALIBRATE.request', 'INVALIDATE.request', 'SPEED.request', 'PID.request', 'TARGET.request'):
    (R / name).unlink(missing_ok=True)

fw_max_hz = 3200
user_max_speed_mm_s = json.loads((R / 'speed_config.json').read_text()).get('max_speed_mm_s', 20.0) if (R / 'speed_config.json').exists() else 20.0
user_max_speed_mm_s = max(5.0, min(60.0, float(user_max_speed_mm_s)))


def clamp_pid(raw, fallback=None):
    base = dict(fallback or {
        'kp': 20.0,
        'ki': 0.0,
        'kd': 3.0,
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
        'gs_pos_ref': num('gs_pos_ref', -45.0, 35.0, base.get('gs_pos_ref', 0.0), decimals=2),
    }


try:
    pid_cfg = clamp_pid(json.loads((R / 'pid_config.json').read_text())) if (R / 'pid_config.json').exists() else clamp_pid({})
except (OSError, ValueError):
    pid_cfg = clamp_pid({})

settings = json.loads((R / 'level_reference.json').read_text()) if (R / 'level_reference.json').exists() else {'roll': 1.87, 'pitch': -1.01}
reference_roll = settings['roll']
reference_pitch = settings['pitch']
target_tilt_deg = 0.0

ports = list(list_ports.comports())
motor = next((p for p in ports if p.vid == 0x0403 and p.pid == 0x6001 and p.serial_number in ('A5069RR4', 'A5069RR4A')), None)
imu = next((p for p in ports if p.vid == 0x10C4 and p.pid == 0xEA60 and p.serial_number == '0001'), None)
if not motor or not imu:
    raise SystemExit('Device identity missing')

state = {
    'pid': os.getpid(),
    'phase': 'connecting',
    'active_control': False,
    'physical_position_feedback': False,
    'limits_mm': [-41.8, 28.2],
    'max_speed_mm_s': user_max_speed_mm_s,
    'fw_max_hz': fw_max_hz,
    'fw_max_speed_mm_s': round(fw_max_hz / 160.0, 1),
    'angle_limit_deg': 7,
    'reference_roll': reference_roll,
    'target_tilt_deg': target_tilt_deg,
    'pid_gains': dict(pid_cfg),
    'pid_terms': {'p': 0.0, 'i': 0.0, 'd': 0.0},
    'gs_scale': 1.0,
}

mot = sensor = None
buffers = [b'', b'']
events = deque(maxlen=200)
samples = deque(maxlen=1000)
ready = False
monitor = False
board = None
board_ver = 0
angles = None
lastimu = lastmotor = 0
nextstatus = nexthb = nextsave = 0
rate = 0.0
previous_roll = None
previous_t = None
pat = re.compile(r'STATUS ref=([01]) phase=([012]) pos=(-?\d+) target=(-?\d+) pulses=(\d+) min=-6688 max=4512')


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


def send(s):
    mot.write((s + '\n').encode())
    if s not in ('KEEPALIVE', 'STATUS'):
        log('TX ' + s)


def pump():
    global buffers, ready, board, angles, lastimu, lastmotor, nextstatus, nexthb, nextsave
    global rate, previous_roll, previous_t, fw_max_hz, board_ver
    now = time.monotonic()
    if (R / 'STOP.request').exists():
        state['pause_requested'] = True
    for i, port in enumerate((sensor, mot)):
        buffers[i] += port.read(port.in_waiting or 0)
        if len(buffers[i]) > 8192:
            raise RuntimeError('Receive overflow')
        while b'\n' in buffers[i]:
            raw, buffers[i] = buffers[i].split(b'\n', 1)
            line = raw.decode(errors='replace').strip()
            if i == 0:
                if not line.startswith('*'):
                    continue
                try:
                    a = [float(x) for x in line[1:].split(',')]
                except ValueError:
                    continue
                if len(a) != 3 or not all(math.isfinite(x) for x in a):
                    continue
                if previous_t is not None and now - previous_t >= 0.005:
                    dt = now - previous_t
                    derivative = (a[0] - previous_roll) / dt
                    alpha = dt / (0.06 + dt)
                    rate += alpha * (derivative - rate)
                    previous_roll = a[0]
                    previous_t = now
                elif previous_t is None:
                    previous_roll = a[0]
                    previous_t = now
                angles = a
                lastimu = now
                samples.append((now, a))
                writer.writerow([now, board['pos'] if board else '', *a, rate, state['phase']])
            else:
                log('RX ' + line)
                events.append(line)
                if line.startswith('ACTUATOR_LIMITED_READY'):
                    if ready or ('v=9 ' not in line and 'v=10 ' not in line):
                        raise RuntimeError('Unexpected restart/firmware')
                    m_hz = re.search(r'max_hz=(\d+)', line)
                    fw_max_hz = int(m_hz.group(1)) if m_hz else 3200
                    state['fw_max_hz'] = fw_max_hz
                    state['fw_max_speed_mm_s'] = round(fw_max_hz / 160.0, 1)
                    state['max_speed_mm_s'] = round(min(user_max_speed_mm_s, fw_max_hz / 160.0), 1)
                    ready = True
                if line.startswith(('FAULT', 'REFUSED')) or (line.startswith('STOPPED') and state['phase'] != 'pausing'):
                    raise RuntimeError(line)
                m = pat.fullmatch(line)
                if m:
                    board = dict(zip(['ref', 'phase', 'pos', 'target', 'pulses'], map(int, m.groups())))
                    lastmotor = now
                    board_ver += 1
                    if monitor and ((state['phase'] != 'calibration_required' and board['ref'] != 1) or (board['ref'] == 1 and not -6688 <= board['pos'] <= 4512)):
                        raise RuntimeError('Position/reference fault')
    if ready and now >= nextstatus:
        send('STATUS')
        nextstatus = now + 0.05
    if monitor and now >= nexthb:
        send('KEEPALIVE')
        nexthb = now + 0.1
    if monitor:
        if now - lastimu > 0.1 or now - lastmotor > 0.5:
            raise RuntimeError('Sensor or motor status stale')
    if now >= nextsave:
        save()
        trace.flush()
        nextsave = now + 0.05
    time.sleep(0.002)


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


def speed(hz):
    target_reply = 'SPEED hz=' + str(hz)
    for _ in range(4):
        events.clear()
        send('SPEED_HZ ' + str(hz))
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            if target_reply in events:
                return
            pump()
    raise TimeoutError('Response timeout')


def pause(reason):
    global target_tilt_deg
    state.update(phase='pausing', active_control=False, pause_reason=reason)
    dwell(0.15)
    until(lambda: board['phase'] == 0, 0.8)
    events.clear()
    send('STOP')
    until(lambda: 'STOPPED reason=command' in events, 0.5)
    send('STATUS')
    dwell(0.1)
    if board['ref'] != 1:
        raise RuntimeError('Position reference lost: physical re-reference required')
    target_tilt_deg = 0.0
    if 'control' in globals():
        control.reset()
    state.update(
        phase='paused',
        pause_requested=False,
        requested_velocity_mm_s=0,
        target_tilt_deg=0.0,
        pid_terms={'p': 0.0, 'i': 0.0, 'd': 0.0},
    )
    (R / 'STOP.request').unlink(missing_ok=True)
    save()


try:
    trace = (R / 'trace.csv').open('w', newline='')
    writer = csv.writer(trace)
    writer.writerow(['time', 'position_pulses', 'roll', 'pitch', 'yaw', 'filtered_roll_rate', 'phase'])
    sensor = serial.Serial()
    sensor.port = imu.device
    sensor.baudrate = 115200
    sensor.timeout = 0
    sensor.dtr = False
    sensor.rts = False
    sensor.open()
    mot = serial.Serial(motor.device, 115200, timeout=0, write_timeout=0.2)
    until(lambda: ready and board is not None and angles is not None and 'LIMITS_TEST_PASS cases=22414' in events, 6)
    if board['ref'] or board['pos'] != 0:
        raise RuntimeError('Unexpected boot state')
    monitor = True
    state.update(phase='calibration_required', pause_reason='Power-cycle/startup: calibration required')
    save()
    control = Controller(
        kp=pid_cfg['kp'],
        ki=pid_cfg['ki'],
        kd=pid_cfg['kd'],
        deadband=pid_cfg['deadband'],
        fast_max_speed=min(user_max_speed_mm_s, fw_max_hz / 160.0),
        gs_enabled=pid_cfg['gs_enabled'],
        gs_k_ref=pid_cfg['gs_k_ref'],
        gs_slope=pid_cfg['gs_slope'],
        gs_pos_ref=pid_cfg['gs_pos_ref'],
    )
    last = time.monotonic()
    pending = False
    pending_target = None
    pending_at = 0
    pending_idle_hits = 0
    last_board_ver = board_ver
    residual = 0
    last_hz = 160
    last_issue = 0
    start = 0
    seen = set()

    while True:
        pump()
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
                send('CLEAR_REFERENCE')
                until(lambda: board['ref'] == 0, 1)
            (R / 'INVALIDATE.request').unlink(missing_ok=True)
            state.update(active_control=False, pause_reason='Calibration required')
            save()

        calibration = R / 'CALIBRATE.request'
        if calibration.exists():
            data = json.loads(calibration.read_text())
            if data['id'] not in seen:
                seen.add(data['id'])
                try:
                    if state['phase'] != 'calibration_required' or board['ref'] != 0:
                        raise ValueError('Enter calibration mode first')
                    confirmed = confirmed_position(data['retraction_mm'], data['extension_mm'], data.get('motor_power_on_confirmed'))
                    send('REFERENCE_PULSES ' + str(confirmed))
                    until(lambda: board['ref'] == 1 and board['pos'] == confirmed, 1)
                    tilt_in = data.get('current_tilt_deg')
                    if tilt_in is not None or data.get('physically_level_confirmed'):
                        tilt_deg_in = 0.0 if tilt_in is None else float(tilt_in)
                        if not math.isfinite(tilt_deg_in) or not -15.0 <= tilt_deg_in <= 15.0:
                            raise ValueError('Current tilt must be between -15 and +15 deg')
                        dwell(1)
                        selected = [a for t, a in samples if t > time.monotonic() - 0.8]
                        if len(selected) < 40 or max(a[0] for a in selected) - min(a[0] for a in selected) > 0.15:
                            raise ValueError('Chassis not stable for level reference')
                        reference_roll = statistics.mean(a[0] for a in selected) - tilt_deg_in
                        reference_pitch = statistics.mean(a[1] for a in selected)
                        (R / 'level_reference.json').write_text(json.dumps({'roll': reference_roll, 'pitch': reference_pitch}))
                    now = time.monotonic()
                    target_tilt_deg = 0.0
                    state.update(
                        phase='paused',
                        pause_reason='Calibration complete: press Restart',
                        reference_roll=reference_roll,
                        tilt_deg=angles[0] - reference_roll,
                        target_tilt_deg=0.0,
                        error_deg=angles[0] - reference_roll,
                        calibration=data,
                    )
                    state.pop('calibration_error', None)
                    save()
                except ValueError as e:
                    if board['ref'] == 1:
                        state['phase'] = 'calibration_required'
                        send('CLEAR_REFERENCE')
                        until(lambda: board['ref'] == 0, 1)
                    state['calibration_error'] = str(e)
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
                    pos = board['pos']
                    if abs(err_level) > 7 or abs(angles[1] - reference_pitch) > 7:
                        state['pause_reason'] = 'Outside +/-7 degrees: reposition chassis before restart'
                    elif (pos >= 4512 and err_level < -0.2) or (pos <= -6688 and err_level > 0.2):
                        state['pause_reason'] = 'No travel available in required direction: reposition chassis'
                    else:
                        now = time.monotonic()
                        target_tilt_deg = 0.0
                        control = Controller(
                            kp=pid_cfg['kp'],
                            ki=pid_cfg['ki'],
                            kd=pid_cfg['kd'],
                            deadband=pid_cfg['deadband'],
                            fast_max_speed=min(user_max_speed_mm_s, fw_max_hz / 160.0),
                            gs_enabled=pid_cfg['gs_enabled'],
                            gs_k_ref=pid_cfg['gs_k_ref'],
                            gs_slope=pid_cfg['gs_slope'],
                            gs_pos_ref=pid_cfg['gs_pos_ref'],
                        )
                        last = now
                        start = now
                        pending = False
                        pending_target = None
                        pending_idle_hits = 0
                        residual = 0
                        last_issue = now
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
                user_max_speed_mm_s = max(5.0, min(60.0, float(sdata['max_speed_mm_s'])))
                (R / 'speed_config.json').write_text(json.dumps({'max_speed_mm_s': user_max_speed_mm_s}))
                control.fast_max_speed = min(user_max_speed_mm_s, fw_max_hz / 160.0)
                state['max_speed_mm_s'] = round(control.fast_max_speed, 1)
                save()
            except (OSError, ValueError, KeyError):
                pass
            spd_req.unlink(missing_ok=True)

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
            continue
        if abs(angles[0] - reference_roll) > 7 or abs(angles[1] - reference_pitch) > 7:
            pause('Angle exceeded +/-7 degrees')
            continue
        if now - start >= 600:
            pause('Ten-minute test complete; restart available')
            continue
        if now - last < 0.02:
            continue

        dt = now - last
        last = now
        err = (angles[0] - reference_roll) - target_tilt_deg
        v = control.update(err, rate, board['pos'] / 160, dt, now - lastimu, board['ref'] == 1)
        state.update(
            tilt_deg=angles[0] - reference_roll,
            target_tilt_deg=round(target_tilt_deg, 3),
            error_deg=err,
            filtered_rate_deg_s=rate,
            requested_velocity_mm_s=v,
            pid_terms={'p': round(control.last_p, 2), 'i': round(control.last_i, 2), 'd': round(control.last_d, 2)},
            gs_scale=round(control.last_gs_scale, 3),
            elapsed_seconds=round(now - start, 1),
        )

        if pending:
            if board_ver != last_board_ver:
                last_board_ver = board_ver
                if board['phase'] == 0 and board['pos'] == pending_target:
                    pending_idle_hits += 1
                else:
                    pending_idle_hits = 0
            if (('DONE' in events or 'DONE unchanged' in events) and board['phase'] == 0 and board['pos'] == pending_target) or pending_idle_hits >= 2:
                pending = False
                pending_idle_hits = 0
            elif now - pending_at > 0.8:
                raise RuntimeError('Micro-move completion timeout')

        fast_mode = abs(err) > 0.8
        issue_period = 0.04 if fast_mode else 0.08
        if not pending and now - last_issue >= issue_period:
            dt_issue = min(issue_period, now - last_issue)
            last_issue = now
            err = (angles[0] - reference_roll) - target_tilt_deg
            if (abs(err) <= control.deadband and abs(rate) < 0.2) or abs(v) < 0.5:
                residual = 0
                continue
            if (board['pos'] >= 4512 and err < -control.deadband) or (board['pos'] <= -6688 and err > control.deadband):
                pause('Travel boundary reached')
                continue
            if residual * v < 0:
                residual = 0
            if fast_mode:
                hz = max(160, min(fw_max_hz, round(abs(v) * 160 / 80) * 80))
                max_step = max(16, min(480, round(hz * 0.04)))
            else:
                hz = max(160, min(fw_max_hz, round(abs(v) * 160)))
                max_step = max(16, min(240, round(hz * 0.08)))
            residual = max(-max_step, min(max_step, residual + v * dt_issue * 160))
            delta = max(-max_step, min(max_step, math.trunc(residual)))
            if delta:
                target = max(-6688, min(4512, board['pos'] + delta))
                delta = target - board['pos']
                if not delta:
                    continue
                if hz != last_hz:
                    speed(hz)
                    last_hz = hz
                events.clear()
                send('MOVE_PULSES ' + str(target))
                pending = True
                pending_target = target
                pending_at = time.monotonic()
                pending_idle_hits = 0
                last_board_ver = board_ver
                residual -= delta
except BaseException as e:
    state['stop_reason'] = str(e)
    log('ERROR ' + str(e))
finally:
    if mot and mot.is_open:
        try:
            mot.write(b'STOP\n')
            end = time.monotonic() + 1
            reply = b''
            while time.monotonic() < end:
                reply += mot.read(mot.in_waiting or 0)
                time.sleep(0.01)
            state['stop_acknowledged'] = b'STOPPED reason=command' in reply
            log('FINAL ' + reply.decode(errors='replace'))
        except Exception as e:
            state['stop_error'] = str(e)
        mot.close()
    if sensor and sensor.is_open:
        sensor.close()
    if 'trace' in globals():
        trace.close()
    state.update(phase='closed', active_control=False)
    save()
