#!/usr/bin/env python3
"""Standalone Jetson bridge for Suspension PID Tuning (no Dynamixel wheel motors required)."""
import json
import secrets
import select
import signal
import subprocess
import sys
import time
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
SUSP_DIR = BASE_DIR / "suspension"


def emit(obj):
    sys.stdout.write(json.dumps(obj) + "\n")
    sys.stdout.flush()


def write_susp_request(name, payload):
    pending = SUSP_DIR / f"{name}.pending"
    target = SUSP_DIR / f"{name}.request"
    pending.write_text(json.dumps(payload))
    pending.replace(target)


def read_suspension(susp_proc):
    state_path = SUSP_DIR / "state.json"
    data = None
    try:
        data = json.loads(state_path.read_text())
    except (OSError, ValueError):
        data = None
    if susp_proc is not None and susp_proc.poll() is not None:
        if isinstance(data, dict):
            data["phase"] = "exited"
            if not data.get("pause_reason"):
                data["pause_reason"] = f"Suspension exited ({susp_proc.returncode})"
            return data
        return {
            "phase": "exited",
            "returncode": susp_proc.returncode,
            "pause_reason": f"Suspension process exited ({susp_proc.returncode})",
        }
    return data if isinstance(data, dict) else {"phase": "connecting", "pause_reason": "Connecting to Pico/IMU..."}


def main():
    if "--check" in sys.argv:
        pico_lib = SUSP_DIR.parent / "pico_wh_setup/python_lib"
        if pico_lib.exists():
            sys.path.insert(0, str(pico_lib))
        sys.path.insert(0, str(SUSP_DIR))
        import serial
        from serial.tools import list_ports
        from pico_actuator import PicoActuator, find_pico_port

        ports = list(list_ports.comports())
        motor = find_pico_port()
        imu_usb = next((p for p in ports if p.vid == 0x10C4 and p.pid == 0xEA60 and p.serial_number == "0001"), None)
        if not motor:
            emit({"type": "error", "message": f"Missing Pico W device (pico={bool(motor)}, usb_imu={bool(imu_usb)})"})
            return 2

        try:
            imu_cfg = json.loads((SUSP_DIR / "imu_config.json").read_text()) if (SUSP_DIR / "imu_config.json").exists() else {}
        except (OSError, ValueError):
            imu_cfg = {}
        rot180 = bool(imu_cfg.get("rotate_180_z", True))

        imu_desc = "pico:UART1(GP8/GP9)"
        imu_streaming = False
        imu_sample = None
        as5600_ok = False
        as5600_mag = 0

        # Primary: check Pico W + UART1 IMU + AS5600
        act = None
        try:
            act = PicoActuator(port=motor.device)
            act.connect(timeout=4.0)
            end = time.monotonic() + 0.6
            while time.monotonic() < end:
                act.pump()
                if act.imu_angles is not None and act.stat_count > 0:
                    break
                time.sleep(0.01)
            as5600_mag = int(act.mag)
            as5600_ok = (act.i2c_err == 0 and act.mag > 0)
            if act.imu_angles is not None:
                imu_streaming = True
                r, p, y = act.imu_angles
                if rot180:
                    y = ((y + 180.0 + 180.0) % 360.0) - 180.0
                    imu_sample = [round(-r, 2), round(-p, 2), round(y, 2)]
                else:
                    imu_sample = [round(r, 2), round(p, 2), round(y, 2)]
        except Exception as e:
            emit({"type": "error", "message": f"Pico check failed: {e}"})
            return 2
        finally:
            if act is not None:
                try:
                    act.close()
                except Exception:
                    pass

        # Fallback: optional CP2102 USB IMU if Pico UART1 not streaming
        if not imu_streaming and imu_usb is not None:
            try:
                s = serial.Serial()
                s.port = imu_usb.device
                s.baudrate = 115200
                s.timeout = 0.05
                s.dtr = False
                s.rts = False
                s.open()
                end = time.monotonic() + 0.30
                buf = b""
                while time.monotonic() < end:
                    buf += s.read(s.in_waiting or 64)
                    if b"*" in buf and b"\n" in buf:
                        imu_streaming = True
                        imu_desc = imu_usb.device
                        break
                s.close()
            except Exception:
                pass

        emit({
            "type": "check_ok",
            "pico": motor.device,
            "motor": motor.device,
            "imu": imu_desc,
            "imu_streaming": imu_streaming,
            "imu_rotate_180_z": rot180,
            "imu_sample": imu_sample,
            "as5600_ok": as5600_ok,
            "as5600_mag": as5600_mag,
        })
        return 0

    susp_proc = None
    susp_out = None
    susp_err = None
    stop_flag = False

    def handle_sig(*_):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    def safe_shutdown():
        if susp_proc is not None and susp_proc.poll() is None:
            try:
                write_susp_request("STOP", {})
            except Exception:
                pass
            time.sleep(0.4)
            if susp_proc.poll() is None:
                susp_proc.terminate()
                try:
                    susp_proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    susp_proc.kill()
        for f in (susp_out, susp_err):
            if f:
                try:
                    f.close()
                except Exception:
                    pass

    try:
        susp_out = (BASE_DIR / "suspension_pid_stdout.log").open("ab")
        susp_err = (BASE_DIR / "suspension_pid_stderr.log").open("ab")
        susp_proc = subprocess.Popen(
            [sys.executable, str(SUSP_DIR / "run.py")],
            cwd=SUSP_DIR,
            stdout=susp_out,
            stderr=susp_err,
        )

        emit({"type": "ready"})
        start_t = time.monotonic()
        next_emit = start_t

        while not stop_flag:
            now = time.monotonic()
            while True:
                rlist, _, _ = select.select([sys.stdin], [], [], 0)
                if not rlist:
                    break
                chunk = sys.stdin.readline()
                if chunk == "":
                    stop_flag = True
                    break
                buf = chunk.strip()
                if not buf:
                    continue
                msg = json.loads(buf)
                mtype = msg.get("type")
                if mtype == "quit":
                    stop_flag = True
                    break
                elif mtype == "susp_calibrate":
                    auto_home = bool(msg.get("auto_home", "retraction_mm" not in msg or "extension_mm" not in msg))
                    payload = {
                        "id": secrets.token_hex(12),
                        "auto_home": auto_home,
                        "motor_power_on_confirmed": bool(msg.get("motor_power_on_confirmed")),
                        "physically_level_confirmed": bool(msg.get("physically_level_confirmed")),
                    }
                    if not auto_home:
                        payload["retraction_mm"] = float(msg["retraction_mm"])
                        payload["extension_mm"] = float(msg["extension_mm"])
                    if msg.get("current_tilt_deg") is not None:
                        payload["current_tilt_deg"] = float(msg["current_tilt_deg"])
                    write_susp_request("CALIBRATE", payload)
                elif mtype == "susp_restart":
                    write_susp_request("RESTART", {"id": secrets.token_hex(12)})
                elif mtype == "susp_stop":
                    write_susp_request("STOP", {})
                elif mtype == "susp_invalidate":
                    write_susp_request("INVALIDATE", {})
                elif mtype == "susp_speed":
                    spd = max(5.0, min(35.2, float(msg["max_speed_mm_s"])))
                    write_susp_request("SPEED", {"max_speed_mm_s": spd})
                elif mtype == "susp_feedback":
                    mode = str(msg.get("mode", "auto")).strip().lower()
                    if mode in ("auto", "encoder", "estimated"):
                        write_susp_request("FEEDBACK", {"mode": mode})
                elif mtype == "susp_pid":
                    payload = {
                        "kp": max(0.0, min(80.0, float(msg.get("kp", 20.0)))),
                        "ki": max(0.0, min(30.0, float(msg.get("ki", 0.0)))),
                        "kd": max(0.0, min(20.0, float(msg.get("kd", 3.0)))),
                        "deadband": max(0.05, min(1.0, float(msg.get("deadband", 0.2)))),
                        "reset_i": bool(msg.get("reset_i", False)),
                        "save": bool(msg.get("save", True)),
                    }
                    if "gs_enabled" in msg:
                        payload["gs_enabled"] = bool(msg["gs_enabled"])
                    if "gs_k_ref" in msg:
                        payload["gs_k_ref"] = max(0.05, min(0.50, float(msg["gs_k_ref"])))
                    if "gs_slope" in msg:
                        payload["gs_slope"] = max(-0.01, min(0.01, float(msg["gs_slope"])))
                    if "gs_pos_ref" in msg:
                        payload["gs_pos_ref"] = max(-180.0, min(180.0, float(msg["gs_pos_ref"])))
                    write_susp_request("PID", payload)
                elif mtype == "susp_target":
                    tgt = max(-3.5, min(3.5, float(msg.get("target_tilt_deg", 0.0))))
                    write_susp_request("TARGET", {"target_tilt_deg": tgt})

            if stop_flag:
                break

            if now >= next_emit:
                susp_state = read_suspension(susp_proc)
                emit({"type": "state", "t": round(now - start_t, 3), "suspension": susp_state})
                if susp_state.get("phase") == "exited":
                    break
                next_emit = now + 0.05

            time.sleep(0.01)
    except Exception as exc:
        emit({"type": "error", "message": str(exc)})
        return 1
    finally:
        safe_shutdown()
        emit({"type": "stopped"})
    return 0


if __name__ == "__main__":
    sys.exit(main())
