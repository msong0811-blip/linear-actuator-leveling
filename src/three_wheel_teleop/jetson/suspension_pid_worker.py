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
    return data if isinstance(data, dict) else {"phase": "connecting", "pause_reason": "Connecting to Arduino/IMU..."}


def main():
    if "--check" in sys.argv:
        sys.path.insert(0, str(SUSP_DIR.parent / "pico_wh_setup/python_lib"))
        from serial.tools import list_ports
        ports = list(list_ports.comports())
        motor = next((p for p in ports if p.vid == 0x0403 and p.pid == 0x6001 and p.serial_number in ("A5069RR4", "A5069RR4A")), None)
        imu = next((p for p in ports if p.vid == 0x10C4 and p.pid == 0xEA60 and p.serial_number == "0001"), None)
        if not motor or not imu:
            emit({"type": "error", "message": f"Missing device (motor={bool(motor)}, imu={bool(imu)})"})
            return 2
        emit({"type": "check_ok", "motor": motor.device, "imu": imu.device})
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
                    payload = {
                        "id": secrets.token_hex(12),
                        "retraction_mm": float(msg["retraction_mm"]),
                        "extension_mm": float(msg["extension_mm"]),
                        "motor_power_on_confirmed": bool(msg.get("motor_power_on_confirmed")),
                        "physically_level_confirmed": bool(msg.get("physically_level_confirmed")),
                    }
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
                    spd = max(5.0, min(60.0, float(msg["max_speed_mm_s"])))
                    write_susp_request("SPEED", {"max_speed_mm_s": spd})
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
                        payload["gs_pos_ref"] = max(-45.0, min(35.0, float(msg["gs_pos_ref"])))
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
