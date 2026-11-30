#!/usr/bin/env python3
"""Standalone Mac Tkinter GUI for tuning the suspension linear actuator PID gains."""
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import queue
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

SSH_HOST = "minseong"
REMOTE_SCRIPT = "~/three_wheel_teleop_20261127/suspension_pid_worker.py"
LOG_DIR = Path.home() / "pid_tuning_logs"

PID_SPECS = [
    ("kp", "P (Kp)", 0.0, 80.0, 0.5, 20.0, "mm/s/°"),
    ("ki", "I (Ki)", 0.0, 30.0, 0.1, 0.0, "mm/s/°·s"),
    ("kd", "D (Kd)", 0.0, 20.0, 0.1, 3.0, "mm/s/(°/s)"),
    ("deadband", "Deadband", 0.05, 1.0, 0.01, 0.20, "°"),
]


class SuspensionPidTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("서스펜션 모터 PID 게인 튜닝 프로그램 (Jetson: minseong)")
        self.root.geometry("1160x780")
        self.root.minsize(1000, 700)

        self.proc = None
        self.rx_queue: queue.Queue = queue.Queue()
        self.running = False
        self.flashing = False
        self.closing = False
        self.paused_plot = False

        self.fw_max_speed = 20.0
        self.susp_speed_var = tk.DoubleVar(value=30.0)
        self.last_sent_susp_speed = None

        self.retract_var = tk.StringVar(value="45.0")
        self.extend_var = tk.StringVar(value="25.0")
        self.sum_var = tk.StringVar(value="합계: 70.0 mm")
        self.motor_power_var = tk.BooleanVar(value=False)
        self.cal_mode_var = tk.StringVar(value="measure")
        self.current_tilt_var = tk.StringVar(value="0.0")

        # PID variables
        self.pid_scale_vars: dict[str, tk.DoubleVar] = {}
        self.pid_entry_vars: dict[str, tk.StringVar] = {}
        self.pid_live_vars: dict[str, tk.StringVar] = {}
        for key, _lbl, _lo, _hi, _res, default, _unit in PID_SPECS:
            self.pid_scale_vars[key] = tk.DoubleVar(value=default)
            self.pid_entry_vars[key] = tk.StringVar(value=f"{default:.2f}")
            self.pid_live_vars[key] = tk.StringVar(value=f"보드: {default:.2f}")

        self.auto_apply_var = tk.BooleanVar(value=True)
        self.window_sec_var = tk.DoubleVar(value=15.0)
        self.target_entry_var = tk.StringVar(value="0.0")
        self._updating_pid_widgets = False
        self._pid_debounce_id = None
        self._synced_initial_pid = False

        # Status strings
        self.status_var = tk.StringVar(value="대기 중 — '서스펜션 단독 연결'을 누르세요 (바퀴 모터 전원 불필요)")
        self.phase_var = tk.StringVar(value="상태: 연결 전")
        self.err_msg_var = tk.StringVar(value="")
        self.save_note_var = tk.StringVar(value="")
        self.telemetry_main_var = tk.StringVar(value="현재각: -  |  목표각: 0.00°  |  오차: -  |  각속도: -")
        self.telemetry_pid_var = tk.StringVar(value="P: -  |  I: -  |  D: -  |  명령속도: -  |  위치: -")
        self.step_metrics_var = tk.StringVar(value="스텝 분석: 목표 각도 버튼을 눌러 스텝 응답을 측정하세요")

        # Plot history: list of dicts
        self.history: deque[dict] = deque(maxlen=4000)
        self.t0_local = time.monotonic()
        self.last_target_val = 0.0
        self.step_info = None  # dict tracking step response metrics

        self._build_ui()
        self._bind_keys()
        self.retract_var.trace_add("write", lambda *_: self._update_sum_label())
        self.extend_var.trace_add("write", lambda *_: self._update_sum_label())
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self._tick_rx)
        self.root.after(100, self._redraw_plots)

    def _build_ui(self):
        # Top status & connection bar
        top = ttk.Frame(self.root)
        top.pack(fill="x", padx=10, pady=(8, 4))
        ttk.Label(top, textvariable=self.status_var, font=("AppleGothic", 12, "bold")).pack(side="left", anchor="w")

        btn_bar = ttk.Frame(self.root)
        btn_bar.pack(fill="x", padx=10, pady=(0, 6))
        self.start_btn = ttk.Button(btn_bar, text="서스펜션 단독 연결", command=self.start_worker)
        self.start_btn.pack(side="left", padx=(0, 6))
        self.stop_btn = ttk.Button(btn_bar, text="연결 종료 / 정지 (Esc/Q)", command=self.stop_worker, state="disabled")
        self.stop_btn.pack(side="left", padx=(0, 6))
        self.flash_btn = ttk.Button(btn_bar, text="고속 펌웨어(60mm/s) 업로드", command=self.flash_firmware)
        self.flash_btn.pack(side="right")

        # Main 2-column paned/grid layout
        body = ttk.Frame(self.root)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        body.columnconfigure(0, weight=0)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body, width=430)
        left.grid(row=0, column=0, sticky="ns", padx=(0, 10))
        right = ttk.Frame(body)
        right.grid(row=0, column=1, sticky="nsew")

        self._build_left_controls(left)
        self._build_right_plots(right)

    def _build_left_controls(self, parent: ttk.Frame):
        # 1. Status & Calibration
        cal_box = ttk.LabelFrame(parent, text="1. 서스펜션 상태 및 캘리브레이션")
        cal_box.pack(fill="x", pady=(0, 6))
        ttk.Label(cal_box, textvariable=self.phase_var, font=("AppleGothic", 10, "bold")).pack(anchor="w", padx=8, pady=(4, 2))
        ttk.Label(cal_box, textvariable=self.err_msg_var, foreground="#c62828", font=("AppleGothic", 9, "bold")).pack(anchor="w", padx=8)

        r1 = ttk.Frame(cal_box)
        r1.pack(fill="x", padx=8, pady=2)
        ttk.Label(r1, text="줄임여유(mm):").pack(side="left")
        ttk.Entry(r1, textvariable=self.retract_var, width=6).pack(side="left", padx=(2, 8))
        ttk.Label(r1, text="늘림여유(mm):").pack(side="left")
        ttk.Entry(r1, textvariable=self.extend_var, width=6).pack(side="left", padx=(2, 8))
        ttk.Label(r1, textvariable=self.sum_var, font=("AppleGothic", 9, "bold")).pack(side="left")

        r2 = ttk.Frame(cal_box)
        r2.pack(fill="x", padx=8, pady=2)
        ttk.Checkbutton(r2, text="전원 ON 확인", variable=self.motor_power_var).pack(side="left", padx=(0, 8))
        ttk.Radiobutton(r2, text="현재각(°):", variable=self.cal_mode_var, value="measure").pack(side="left")
        ttk.Entry(r2, textvariable=self.current_tilt_var, width=5).pack(side="left", padx=(2, 6))
        ttk.Radiobutton(r2, text="기존 기준 유지", variable=self.cal_mode_var, value="saved").pack(side="left")

        r3 = ttk.Frame(cal_box)
        r3.pack(fill="x", padx=8, pady=(4, 6))
        self.cal_btn = ttk.Button(r3, text="캘리브레이션 적용", command=self.send_calibrate, state="disabled")
        self.cal_btn.pack(side="left", padx=(0, 4))
        self.susp_start_btn = ttk.Button(r3, text="PID 제어 시작", command=lambda: self._send_cmd("susp_restart"), state="disabled")
        self.susp_start_btn.pack(side="left", padx=(0, 4))
        self.susp_stop_btn = ttk.Button(r3, text="정지", command=lambda: self._send_cmd("susp_stop"), state="disabled")
        self.susp_stop_btn.pack(side="left", padx=(0, 4))
        self.susp_inv_btn = ttk.Button(r3, text="영점 재설정", command=lambda: self._send_cmd("susp_invalidate"), state="disabled")
        self.susp_inv_btn.pack(side="left")

        # 2. Speed Limit
        spd_box = ttk.LabelFrame(parent, text="2. 최대 속도 제한 (mm/s)")
        spd_box.pack(fill="x", pady=(0, 6))
        self.spd_label = ttk.Label(spd_box, text="", font=("AppleGothic", 9, "bold"))
        self.spd_label.pack(anchor="w", padx=8, pady=(3, 0))
        spd_row = ttk.Frame(spd_box)
        spd_row.pack(fill="x", padx=8, pady=(2, 5))
        ttk.Scale(
            spd_row,
            from_=5.0,
            to=60.0,
            variable=self.susp_speed_var,
            command=lambda *_: self._on_speed_change(),
        ).pack(side="left", fill="x", expand=True, padx=(0, 6))
        for val in (10, 20, 30, 50, 60):
            ttk.Button(spd_row, text=str(val), width=3, command=lambda v=val: self._set_speed_preset(v)).pack(side="left", padx=1)
        self._update_speed_label()

        # 3. PID Gain Tuning
        pid_box = ttk.LabelFrame(parent, text="3. PID 게인 실시간 조절 (수평 유지 가동 중 실시간 반영)")
        pid_box.pack(fill="x", pady=(0, 6))

        for key, label, lo, hi, _res, _default, unit in PID_SPECS:
            row = ttk.Frame(pid_box)
            row.pack(fill="x", padx=8, pady=3)
            ttk.Label(row, text=label, width=9, font=("AppleGothic", 10, "bold")).pack(side="left")
            ttk.Scale(
                row,
                from_=lo,
                to=hi,
                variable=self.pid_scale_vars[key],
                command=lambda _v, k=key: self._on_pid_scale(k),
            ).pack(side="left", fill="x", expand=True, padx=(4, 6))
            ent = ttk.Entry(row, textvariable=self.pid_entry_vars[key], width=7, justify="right")
            ent.pack(side="left")
            ent.bind("<Return>", lambda _e, k=key: self._on_pid_entry(k))
            ent.bind("<FocusOut>", lambda _e, k=key: self._on_pid_entry(k))
            ttk.Label(row, text=unit, width=8, font=("Menlo", 8)).pack(side="left", padx=(3, 2))
            ttk.Label(row, textvariable=self.pid_live_vars[key], width=11, font=("Menlo", 9), foreground="#1565c0").pack(side="left")

        opt_row = ttk.Frame(pid_box)
        opt_row.pack(fill="x", padx=8, pady=(2, 2))
        ttk.Checkbutton(
            opt_row,
            text="슬라이더 이동 시 즉시 테스트 반영 (저장 안 함)",
            variable=self.auto_apply_var,
        ).pack(side="left")

        pid_btn1 = ttk.Frame(pid_box)
        pid_btn1.pack(fill="x", padx=8, pady=(2, 2))
        self.apply_test_btn = ttk.Button(pid_btn1, text="즉시 테스트 반영", command=lambda: self.send_pid(save=False), state="disabled")
        self.apply_test_btn.pack(side="left", padx=(0, 4))
        self.save_pid_btn = ttk.Button(pid_btn1, text="적용 및 저장 (주행프로그램 반영)", command=lambda: self.send_pid(save=True), state="disabled")
        self.save_pid_btn.pack(side="left", padx=(0, 4))

        pid_btn2 = ttk.Frame(pid_box)
        pid_btn2.pack(fill="x", padx=8, pady=(2, 4))
        self.reset_i_btn = ttk.Button(pid_btn2, text="적분(I) 초기화", command=lambda: self.send_pid(save=False, reset_i=True), state="disabled")
        self.reset_i_btn.pack(side="left", padx=(0, 4))
        ttk.Button(pid_btn2, text="보드값 불러오기", command=self._pull_board_pid).pack(side="left", padx=(0, 4))
        ttk.Button(pid_btn2, text="기본(20/0/3)", command=lambda: self._apply_preset(20.0, 0.0, 3.0, 0.20)).pack(side="left", padx=2)
        ttk.Button(pid_btn2, text="강화(28/2/3.5)", command=lambda: self._apply_preset(28.0, 2.0, 3.5, 0.15)).pack(side="left", padx=2)
        ttk.Button(pid_btn2, text="완만(15/0/4)", command=lambda: self._apply_preset(15.0, 0.0, 4.0, 0.20)).pack(side="left", padx=2)

        ttk.Label(pid_box, textvariable=self.save_note_var, foreground="#2e7d32", font=("AppleGothic", 9, "bold")).pack(anchor="w", padx=8, pady=(0, 4))

        # 4. Step Response Setpoint Tester
        step_box = ttk.LabelFrame(parent, text="4. 스텝 응답 테스트 (목표 각도 오프셋 입력 → 그래프 반응 측정)")
        step_box.pack(fill="x", pady=(0, 4))
        step_row1 = ttk.Frame(step_box)
        step_row1.pack(fill="x", padx=8, pady=(4, 2))
        self.step_btns: list[ttk.Button] = []
        for deg in (-2.0, -1.0, 0.0, 1.0, 2.0):
            lbl = "0.0°(수평)" if deg == 0.0 else f"{deg:+.1f}°"
            b = ttk.Button(step_row1, text=lbl, width=8, command=lambda d=deg: self.send_target(d), state="disabled")
            b.pack(side="left", padx=2)
            self.step_btns.append(b)

        step_row2 = ttk.Frame(step_box)
        step_row2.pack(fill="x", padx=8, pady=(2, 6))
        ttk.Label(step_row2, text="직접 목표(°):").pack(side="left")
        tgt_ent = ttk.Entry(step_row2, textvariable=self.target_entry_var, width=7)
        tgt_ent.pack(side="left", padx=(4, 6))
        tgt_ent.bind("<Return>", lambda _e: self._send_target_from_entry())
        self.tgt_go_btn = ttk.Button(step_row2, text="목표 각도 적용", command=self._send_target_from_entry, state="disabled")
        self.tgt_go_btn.pack(side="left")
        ttk.Label(step_row2, text="(안전범위 -3.5° ~ +3.5°)", font=("AppleGothic", 9), foreground="#666666").pack(side="left", padx=8)

    def _build_right_plots(self, parent: ttk.Frame):
        # Telemetry banner
        tel_box = ttk.LabelFrame(parent, text="실시간 텔레메트리 및 스텝 응답 성능")
        tel_box.pack(fill="x", pady=(0, 6))
        ttk.Label(tel_box, textvariable=self.telemetry_main_var, font=("Menlo", 11, "bold")).pack(anchor="w", padx=8, pady=(4, 1))
        ttk.Label(tel_box, textvariable=self.telemetry_pid_var, font=("Menlo", 10)).pack(anchor="w", padx=8, pady=1)
        ttk.Label(tel_box, textvariable=self.step_metrics_var, font=("AppleGothic", 10, "bold"), foreground="#6a1b9a").pack(anchor="w", padx=8, pady=(2, 4))

        # Plot toolbar
        bar = ttk.Frame(parent)
        bar.pack(fill="x", pady=(0, 4))
        self.pause_plot_btn = ttk.Button(bar, text="그래프 일시정지", command=self._toggle_plot_pause)
        self.pause_plot_btn.pack(side="left", padx=(0, 6))
        ttk.Button(bar, text="그래프 지우기", command=self._clear_history).pack(side="left", padx=(0, 6))
        ttk.Button(bar, text="CSV 로그 저장", command=self._export_csv).pack(side="left", padx=(0, 10))
        ttk.Label(bar, text="시간창:").pack(side="left")
        for sec in (10, 15, 30):
            ttk.Radiobutton(bar, text=f"{sec}초", variable=self.window_sec_var, value=float(sec)).pack(side="left", padx=2)

        # Graph 1: Angle tracking
        g1_box = ttk.LabelFrame(parent, text="그래프 1: 차체 기울기 vs 목표 각도 (°)  [파랑=현재각 | 보라점선=목표각 | 연두음영=Deadband]")
        g1_box.pack(fill="both", expand=True, pady=(0, 6))
        self.angle_canvas = tk.Canvas(g1_box, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc", height=235)
        self.angle_canvas.pack(fill="both", expand=True, padx=4, pady=4)

        # Graph 2: Velocity & Position
        g2_box = ttk.LabelFrame(parent, text="그래프 2: 액추에이터 명령 속도 (초록, mm/s) & 위치 (주황, mm)")
        g2_box.pack(fill="both", expand=True)
        self.act_canvas = tk.Canvas(g2_box, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc", height=225)
        self.act_canvas.pack(fill="both", expand=True, padx=4, pady=4)

    def _bind_keys(self):
        self.root.bind_all("<KeyPress>", self._on_key_press)

    def _on_key_press(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry)):
            return
        ks = (event.keysym or "").lower()
        ch = (event.char or "").lower()
        if ks in ("escape", "q") or ch in ("q", "ㅂ"):
            self.stop_worker()

    def _set_controls_enabled(self, enabled: bool):
        st = "normal" if enabled else "disabled"
        for w in (
            self.cal_btn,
            self.susp_start_btn,
            self.susp_stop_btn,
            self.susp_inv_btn,
            self.apply_test_btn,
            self.save_pid_btn,
            self.reset_i_btn,
            self.tgt_go_btn,
            *self.step_btns,
        ):
            w.config(state=st)

    def _update_sum_label(self):
        try:
            total = float(self.retract_var.get()) + float(self.extend_var.get())
            ok = abs(total - 70.0) <= 0.02
            self.sum_var.set(f"합계: {total:.1f} mm ({'정상' if ok else '70.0 맞춰야 함'})")
        except ValueError:
            self.sum_var.set("합계: 숫자 입력 필요")

    def _set_speed_preset(self, val: float):
        self.susp_speed_var.set(float(val))
        self._on_speed_change()

    def _on_speed_change(self):
        self._update_speed_label()
        self._send_speed_if_needed()

    def _update_speed_label(self):
        sel = round(self.susp_speed_var.get(), 1)
        eff = min(sel, self.fw_max_speed)
        self.spd_label.config(text=f"선택 속도: {sel:.0f} mm/s  |  실제 제한: {eff:.0f} mm/s (펌웨어 상한 {self.fw_max_speed:.0f} mm/s)")

    def _send_speed_if_needed(self, force: bool = False):
        sel = round(self.susp_speed_var.get(), 1)
        if self.running and (force or self.last_sent_susp_speed != sel):
            self.last_sent_susp_speed = sel
            self._write_json({"type": "susp_speed", "max_speed_mm_s": sel})

    def _on_pid_scale(self, key: str):
        if self._updating_pid_widgets:
            return
        self._updating_pid_widgets = True
        try:
            val = float(self.pid_scale_vars[key].get())
            self.pid_entry_vars[key].set(f"{val:.2f}")
        finally:
            self._updating_pid_widgets = False
        if self.auto_apply_var.get():
            self._schedule_pid_send()

    def _on_pid_entry(self, key: str):
        if self._updating_pid_widgets:
            return
        spec = next(s for s in PID_SPECS if s[0] == key)
        lo, hi = spec[2], spec[3]
        try:
            val = float(self.pid_entry_vars[key].get())
            if not math.isfinite(val):
                return
        except ValueError:
            return
        val = max(lo, min(hi, val))
        self._updating_pid_widgets = True
        try:
            self.pid_scale_vars[key].set(val)
            self.pid_entry_vars[key].set(f"{val:.2f}")
        finally:
            self._updating_pid_widgets = False
        if self.auto_apply_var.get():
            self._schedule_pid_send()

    def _schedule_pid_send(self):
        if self._pid_debounce_id is not None:
            self.root.after_cancel(self._pid_debounce_id)
        self._pid_debounce_id = self.root.after(120, lambda: self.send_pid(save=False))

    def _current_pid_dict(self) -> dict[str, float]:
        out = {}
        for key, _lbl, lo, hi, _res, default, _unit in PID_SPECS:
            try:
                v = float(self.pid_entry_vars[key].get())
                if not math.isfinite(v):
                    v = float(self.pid_scale_vars[key].get())
            except ValueError:
                v = float(self.pid_scale_vars[key].get())
            out[key] = round(max(lo, min(hi, v)), 3)
        return out

    def _apply_preset(self, kp: float, ki: float, kd: float, deadband: float):
        self._set_pid_widgets({"kp": kp, "ki": ki, "kd": kd, "deadband": deadband})
        if self.running:
            self.send_pid(save=False)

    def _set_pid_widgets(self, pid: dict):
        self._updating_pid_widgets = True
        try:
            for key, _lbl, lo, hi, _res, default, _unit in PID_SPECS:
                val = max(lo, min(hi, float(pid.get(key, default))))
                self.pid_scale_vars[key].set(val)
                self.pid_entry_vars[key].set(f"{val:.2f}")
        finally:
            self._updating_pid_widgets = False

    def _pull_board_pid(self):
        if hasattr(self, "_last_board_pid") and isinstance(self._last_board_pid, dict):
            self._set_pid_widgets(self._last_board_pid)
            self.save_note_var.set("현재 보드의 PID 값을 슬라이더로 불러왔습니다.")

    def send_pid(self, save: bool = False, reset_i: bool = False):
        self._pid_debounce_id = None
        if not self.running:
            return
        payload = self._current_pid_dict()
        payload["type"] = "susp_pid"
        payload["save"] = bool(save)
        payload["reset_i"] = bool(reset_i)
        self._write_json(payload)
        if save:
            self.save_note_var.set(
                f"저장 완료 (pid_config.json): P={payload['kp']:.2f}, I={payload['ki']:.2f}, D={payload['kd']:.2f}, DB={payload['deadband']:.2f}°"
            )
        elif reset_i:
            self.save_note_var.set("적분(I) 누적값을 0으로 초기화했습니다.")
        else:
            self.save_note_var.set(
                f"테스트 반영됨(미저장): P={payload['kp']:.2f}, I={payload['ki']:.2f}, D={payload['kd']:.2f}, DB={payload['deadband']:.2f}°"
            )

    def _send_target_from_entry(self):
        try:
            val = float(self.target_entry_var.get())
            if not math.isfinite(val):
                raise ValueError
        except ValueError:
            self.err_msg_var.set("입력 오류: 목표 각도에 숫자를 입력하세요.")
            return
        self.send_target(val)

    def send_target(self, deg: float):
        deg = round(max(-3.5, min(3.5, float(deg))), 2)
        self.target_entry_var.set(f"{deg:.2f}")
        if not self.running:
            return
        self.err_msg_var.set("")
        self._write_json({"type": "susp_target", "target_tilt_deg": deg})
        # Start step response tracking
        now_t = time.monotonic() - self.t0_local
        cur_tilt = self.history[-1]["tilt"] if self.history else 0.0
        self.step_info = {
            "start_t": now_t,
            "from_tilt": cur_tilt,
            "target": deg,
            "amp": deg - cur_tilt,
            "max_overshoot": 0.0,
            "last_unsettled_t": now_t,
            "settled": False,
        }
        self.last_target_val = deg

    def start_worker(self):
        if self.running or self.flashing:
            return
        self.status_var.set("Jetson 서스펜션 단독 연결 중 (Arduino + IMU 초기화)...")
        self.err_msg_var.set("")
        self.save_note_var.set("")
        self.start_btn.config(state="disabled")
        self.flash_btn.config(state="disabled")
        self.stop_btn.config(state="normal")
        self._set_controls_enabled(True)
        self.running = True
        self.last_sent_susp_speed = None
        self._synced_initial_pid = False
        self.t0_local = time.monotonic()
        self.history.clear()
        self.step_info = None

        self.proc = subprocess.Popen(
            ["ssh", "-o", "BatchMode=yes", SSH_HOST, f"python3 -u {REMOTE_SCRIPT}"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        threading.Thread(target=self._reader_thread, args=(self.proc.stdout,), daemon=True).start()
        threading.Thread(target=self._stderr_thread, args=(self.proc.stderr,), daemon=True).start()

    def flash_firmware(self):
        if self.running or self.flashing:
            return
        self.flashing = True
        self.start_btn.config(state="disabled")
        self.flash_btn.config(state="disabled")
        self.status_var.set("Arduino 고속 펌웨어(최대 60 mm/s) 업로드 중...")
        self.err_msg_var.set("")

        def worker():
            res = subprocess.run(
                ["ssh", "-o", "BatchMode=yes", SSH_HOST, "python3 ~/three_wheel_teleop_20261127/upload_firmware.py"],
                capture_output=True,
                text=True,
            )
            self.rx_queue.put({
                "type": "flash_done",
                "returncode": res.returncode,
                "stdout": res.stdout.strip(),
                "stderr": res.stderr.strip(),
            })

        threading.Thread(target=worker, daemon=True).start()

    def stop_worker(self):
        if self.proc and self.proc.poll() is None:
            try:
                if self.proc.stdin:
                    self.proc.stdin.write(json.dumps({"type": "quit"}) + "\n")
                    self.proc.stdin.flush()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=3.0)
            except Exception:
                self.proc.terminate()
        self.running = False
        self.start_btn.config(state="normal")
        self.flash_btn.config(state="normal")
        self.stop_btn.config(state="disabled")
        self._set_controls_enabled(False)
        self.status_var.set("정지됨 (서스펜션 단독 연결 종료)")

    def _write_json(self, payload: dict):
        if self.running and self.proc and self.proc.poll() is None and self.proc.stdin:
            try:
                self.proc.stdin.write(json.dumps(payload) + "\n")
                self.proc.stdin.flush()
            except Exception:
                pass

    def _send_cmd(self, cmd_type: str):
        self.err_msg_var.set("")
        self._write_json({"type": cmd_type})

    def send_calibrate(self):
        try:
            ret = float(self.retract_var.get())
            ext = float(self.extend_var.get())
        except ValueError:
            self.err_msg_var.set("입력 오류: 줄임여유/늘림여유에 숫자를 입력하세요.")
            return
        payload = {
            "type": "susp_calibrate",
            "retraction_mm": ret,
            "extension_mm": ext,
            "motor_power_on_confirmed": bool(self.motor_power_var.get()),
            "physically_level_confirmed": False,
        }
        if self.cal_mode_var.get() == "measure":
            try:
                tilt = float(self.current_tilt_var.get())
            except ValueError:
                self.err_msg_var.set("입력 오류: 현재각(°)에 숫자를 입력하세요.")
                return
            payload["current_tilt_deg"] = tilt
        self.err_msg_var.set("")
        self._write_json(payload)

    def _reader_thread(self, stream):
        try:
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                try:
                    self.rx_queue.put(json.loads(line))
                except json.JSONDecodeError:
                    self.rx_queue.put({"type": "error", "message": line})
        finally:
            self.rx_queue.put({"type": "eof"})

    def _stderr_thread(self, stream):
        for line in stream:
            line = line.strip()
            if line:
                self.rx_queue.put({"type": "stderr", "message": line})

    def _tick_rx(self):
        while True:
            try:
                msg = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            mtype = msg.get("type")
            if mtype == "ready":
                self.status_var.set("서스펜션 단독 연결 완료 — 캘리브레이션 후 'PID 제어 시작'을 누르세요")
                self._send_speed_if_needed(force=True)
            elif mtype == "flash_done":
                self.flashing = False
                if not self.running:
                    self.start_btn.config(state="normal")
                    self.flash_btn.config(state="normal")
                if msg.get("returncode") == 0:
                    self.fw_max_speed = 60.0
                    self._update_speed_label()
                    self.status_var.set("고속 펌웨어(60mm/s) 업로드 완료!")
                else:
                    err = msg.get("stderr") or msg.get("stdout") or "업로드 실패"
                    self.status_var.set("펌웨어 업로드 실패")
                    self.err_msg_var.set(err.splitlines()[-1][:120])
            elif mtype == "state":
                s = msg.get("suspension") or {}
                t_rel = msg.get("t")
                if t_rel is None:
                    t_rel = time.monotonic() - self.t0_local
                self._handle_susp_state(s, float(t_rel))
            elif mtype in ("error", "stderr"):
                self.status_var.set(f"오류/중단: {msg.get('message', '')}")
                self.running = False
                self.start_btn.config(state="normal")
                self.flash_btn.config(state="normal")
                self.stop_btn.config(state="disabled")
                self._set_controls_enabled(False)
            elif mtype in ("stopped", "eof"):
                if self.running:
                    self.running = False
                    self.start_btn.config(state="normal")
                    self.flash_btn.config(state="normal")
                    self.stop_btn.config(state="disabled")
                    self._set_controls_enabled(False)
                    if "오류" not in self.status_var.get():
                        self.status_var.set("서스펜션 연결 종료됨")
        if not self.closing:
            self.root.after(25, self._tick_rx)

    def _handle_susp_state(self, s: dict, t_rel: float):
        phase = s.get("phase", "unknown")
        reason = s.get("pause_reason") or ""
        phase_map = {
            "connecting": "연결 중 (Arduino/IMU 초기화)",
            "calibration_required": "캘리브레이션 필요 (줄임/늘림여유 적용)",
            "paused": "준비/정지됨 ('PID 제어 시작' 가능)",
            "maintaining": "PID 수평 제어 가동 중 (ACTIVE)",
            "pausing": "정지 중...",
            "exited": "서스펜션 프로세스 종료됨",
        }
        self.phase_var.set(f"상태: {phase_map.get(phase, phase)}" + (f" — {reason}" if reason else ""))
        cal_err = s.get("calibration_error") or s.get("stop_reason") or ""
        if cal_err:
            self.err_msg_var.set(cal_err)

        fw_cap = s.get("fw_max_speed_mm_s")
        if isinstance(fw_cap, (int, float)) and fw_cap > 0 and abs(float(fw_cap) - self.fw_max_speed) > 0.05:
            self.fw_max_speed = float(fw_cap)
            self._update_speed_label()

        pid_gains = s.get("pid_gains")
        if isinstance(pid_gains, dict):
            self._last_board_pid = dict(pid_gains)
            for key, _lbl, _lo, _hi, _res, default, _unit in PID_SPECS:
                val = float(pid_gains.get(key, default))
                self.pid_live_vars[key].set(f"보드: {val:.2f}")
            if not self._synced_initial_pid:
                self._synced_initial_pid = True
                self._set_pid_widgets(pid_gains)

        imu = s.get("imu")
        board = s.get("board")
        ref_roll = s.get("reference_roll")
        target = float(s.get("target_tilt_deg", 0.0) or 0.0)
        rate = float(s.get("filtered_rate_deg_s", 0.0) or 0.0)
        vel = float(s.get("requested_velocity_mm_s", 0.0) or 0.0)
        terms = s.get("pid_terms") or {}
        p_t = float(terms.get("p", 0.0) or 0.0)
        i_t = float(terms.get("i", 0.0) or 0.0)
        d_t = float(terms.get("d", 0.0) or 0.0)

        if isinstance(imu, list) and len(imu) >= 2:
            if s.get("tilt_deg") is not None:
                tilt = float(s["tilt_deg"])
            elif ref_roll is not None:
                tilt = float(imu[0]) - float(ref_roll)
            else:
                tilt = float(imu[0])
            err = float(s.get("error_deg")) if s.get("error_deg") is not None else (tilt - target)
            pos_mm = (board.get("pos", 0) / 160.0) if isinstance(board, dict) else 0.0

            self.telemetry_main_var.set(
                f"현재각: {tilt:+.2f}°  |  목표각: {target:+.2f}°  |  오차: {err:+.2f}°  |  각속도: {rate:+.2f}°/s"
            )
            self.telemetry_pid_var.set(
                f"P={p_t:+.1f}  I={i_t:+.1f}  D={d_t:+.1f} mm/s  |  명령속도={vel:+.1f} mm/s  |  위치={pos_mm:+.2f} mm"
            )

            sample = {
                "t": t_rel,
                "tilt": tilt,
                "target": target,
                "err": err,
                "rate": rate,
                "vel": vel,
                "pos_mm": pos_mm,
                "p": p_t,
                "i": i_t,
                "d": d_t,
                "phase": phase,
                "deadband": float((pid_gains or {}).get("deadband", 0.2)),
            }
            if not self.paused_plot:
                self.history.append(sample)
            self._update_step_metrics(sample)

    def _update_step_metrics(self, sample: dict):
        if not self.step_info:
            return
        si = self.step_info
        t = sample["t"]
        tilt = sample["tilt"]
        target = si["target"]
        err = tilt - target
        db = max(0.2, sample["deadband"])
        amp = si["amp"]
        # Track overshoot in the direction of the step
        if abs(amp) >= 0.25:
            overshoot = (tilt - target) if amp > 0 else (target - tilt)
            if overshoot > si["max_overshoot"]:
                si["max_overshoot"] = overshoot
        if abs(err) > db:
            si["last_unsettled_t"] = t
            si["settled"] = False
        else:
            if t - si["last_unsettled_t"] >= 0.4:
                si["settled"] = True

        os_deg = max(0.0, si["max_overshoot"])
        os_pct = (os_deg / abs(amp) * 100.0) if abs(amp) >= 0.25 else 0.0
        settle_s = max(0.0, si["last_unsettled_t"] - si["start_t"])
        status_txt = "정착완료" if si["settled"] else "추종중"
        self.step_metrics_var.set(
            f"스텝({si['from_tilt']:+.1f}°→{target:+.1f}°): 최대오버슈트={os_deg:.2f}° ({os_pct:.0f}%)  |  정착시간≈{settle_s:.2f}s ({status_txt})  |  현재오차={err:+.2f}°"
        )

    def _toggle_plot_pause(self):
        self.paused_plot = not self.paused_plot
        self.pause_plot_btn.config(text="그래프 재개" if self.paused_plot else "그래프 일시정지")

    def _clear_history(self):
        self.history.clear()
        self.step_info = None
        self.step_metrics_var.set("스텝 분석: 그래프 초기화됨")

    def _export_csv(self):
        if not self.history:
            self.save_note_var.set("저장할 그래프 데이터가 없습니다.")
            return
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        pid = self._current_pid_dict()
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        fname = LOG_DIR / f"pid_{ts}_P{pid['kp']:.1f}_I{pid['ki']:.1f}_D{pid['kd']:.1f}.csv"
        with fname.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["# pid_gains", json.dumps(pid)])
            w.writerow(["t_s", "target_deg", "tilt_deg", "error_deg", "rate_deg_s", "vel_mm_s", "pos_mm", "p_term", "i_term", "d_term", "phase"])
            for s in list(self.history):
                w.writerow([
                    f"{s['t']:.3f}",
                    f"{s['target']:.3f}",
                    f"{s['tilt']:.3f}",
                    f"{s['err']:.3f}",
                    f"{s['rate']:.3f}",
                    f"{s['vel']:.2f}",
                    f"{s['pos_mm']:.3f}",
                    f"{s['p']:.2f}",
                    f"{s['i']:.2f}",
                    f"{s['d']:.2f}",
                    s["phase"],
                ])
        self.save_note_var.set(f"CSV 저장 완료: {fname}")

    def _redraw_plots(self):
        self._draw_angle_plot()
        self._draw_actuator_plot()
        if not self.closing:
            self.root.after(60, self._redraw_plots)

    def _draw_angle_plot(self):
        c = self.angle_canvas
        w = max(320, c.winfo_width())
        h = max(180, c.winfo_height())
        c.delete("all")
        ml, mr, mt, mb = 50, 20, 14, 24
        pw = max(10, w - ml - mr)
        ph = max(10, h - mt - mb)

        win = max(5.0, float(self.window_sec_var.get()))
        samples = list(self.history)
        t_end = samples[-1]["t"] if samples else 0.0
        t_start = t_end - win
        vis = [s for s in samples if s["t"] >= t_start]

        peak = 2.5
        for s in vis:
            peak = max(peak, abs(s["tilt"]) + 0.5, abs(s["target"]) + 0.8)
        y_lim = min(7.0, math.ceil(peak * 2.0) / 2.0)

        def to_xy(t_val: float, y_val: float) -> tuple[float, float]:
            x = ml + ((t_val - t_start) / win) * pw
            y = mt + ((y_lim - max(-y_lim, min(y_lim, y_val))) / (2.0 * y_lim)) * ph
            return x, y

        # Grid & axes
        c.create_rectangle(ml, mt, ml + pw, mt + ph, outline="#cccccc")
        step_y = 1.0 if y_lim <= 4.0 else 2.0
        yv = -math.floor(y_lim)
        while yv <= y_lim + 1e-6:
            _, py = to_xy(t_start, yv)
            col = "#bbbbbb" if abs(yv) < 1e-6 else "#eeeeee"
            dash = (4, 3) if abs(yv) < 1e-6 else None
            c.create_line(ml, py, ml + pw, py, fill=col, dash=dash)
            c.create_text(ml - 6, py, text=f"{yv:+.0f}°", anchor="e", font=("Menlo", 9), fill="#555555")
            yv += step_y

        for sec_ago in range(0, int(win) + 1, 5):
            tx, _ = to_xy(t_end - sec_ago, 0.0)
            c.create_line(tx, mt, tx, mt + ph, fill="#f2f2f2")
            c.create_text(tx, mt + ph + 11, text=f"-{sec_ago}s" if sec_ago else "0s", font=("Menlo", 8), fill="#666666")

        if not vis:
            c.create_text(ml + pw / 2, mt + ph / 2, text="연결 후 데이터가 여기에 실시간으로 표시됩니다", font=("AppleGothic", 11), fill="#888888")
            return

        # Deadband band around latest target
        latest = vis[-1]
        db = latest["deadband"]
        tgt = latest["target"]
        _, y_db_hi = to_xy(t_start, tgt + db)
        _, y_db_lo = to_xy(t_start, tgt - db)
        c.create_rectangle(ml, y_db_hi, ml + pw, y_db_lo, fill="#e8f5e9", outline="")
        c.create_text(ml + 6, y_db_hi + 8, text=f"Deadband ±{db:.2f}°", anchor="w", font=("Menlo", 8), fill="#2e7d32")

        # Fast threshold lines (+/-0.8 deg around target)
        for sign in (-1.0, 1.0):
            _, y_fast = to_xy(t_start, tgt + sign * 0.8)
            c.create_line(ml, y_fast, ml + pw, y_fast, fill="#ffcc80", dash=(3, 4))

        if len(vis) >= 2:
            tgt_pts = []
            tilt_pts = []
            for s in vis:
                x, yt = to_xy(s["t"], s["target"])
                _, ya = to_xy(s["t"], s["tilt"])
                tgt_pts.extend((x, yt))
                tilt_pts.extend((x, ya))
            c.create_line(*tgt_pts, fill="#7b1fa2", width=2, dash=(5, 3))
            c.create_line(*tilt_pts, fill="#1565c0", width=2.2)

    def _draw_actuator_plot(self):
        c = self.act_canvas
        w = max(320, c.winfo_width())
        h = max(170, c.winfo_height())
        c.delete("all")
        ml, mr, mt, mb = 50, 50, 14, 24
        pw = max(10, w - ml - mr)
        ph = max(10, h - mt - mb)

        win = max(5.0, float(self.window_sec_var.get()))
        samples = list(self.history)
        t_end = samples[-1]["t"] if samples else 0.0
        t_start = t_end - win
        vis = [s for s in samples if s["t"] >= t_start]

        v_lim = max(20.0, float(self.susp_speed_var.get()), 60.0 if any(abs(s["vel"]) > 30 for s in vis) else 30.0)
        p_min, p_max = -45.0, 35.0

        def x_of(t_val: float) -> float:
            return ml + ((t_val - t_start) / win) * pw

        def y_vel(v: float) -> float:
            vc = max(-v_lim, min(v_lim, v))
            return mt + ((v_lim - vc) / (2.0 * v_lim)) * ph

        def y_pos(p: float) -> float:
            pc = max(p_min, min(p_max, p))
            return mt + ((p_max - pc) / (p_max - p_min)) * ph

        c.create_rectangle(ml, mt, ml + pw, mt + ph, outline="#cccccc")
        y0 = y_vel(0.0)
        c.create_line(ml, y0, ml + pw, y0, fill="#cccccc", dash=(4, 3))

        for vv in (-v_lim, -v_lim / 2.0, 0.0, v_lim / 2.0, v_lim):
            py = y_vel(vv)
            c.create_line(ml, py, ml + pw, py, fill="#f3f3f3")
            c.create_text(ml - 6, py, text=f"{vv:+.0f}", anchor="e", font=("Menlo", 8), fill="#2e7d32")

        for pp in (-40.0, -20.0, 0.0, 20.0):
            py = y_pos(pp)
            c.create_text(ml + pw + 6, py, text=f"{pp:+.0f}mm", anchor="w", font=("Menlo", 8), fill="#ef6c00")

        c.create_text(ml + 4, mt + 8, text="속도(mm/s)", anchor="w", font=("AppleGothic", 8, "bold"), fill="#2e7d32")
        c.create_text(ml + pw - 4, mt + 8, text="위치(mm)", anchor="e", font=("AppleGothic", 8, "bold"), fill="#ef6c00")

        if len(vis) >= 2:
            vel_pts = []
            pos_pts = []
            for s in vis:
                x = x_of(s["t"])
                vel_pts.extend((x, y_vel(s["vel"])))
                pos_pts.extend((x, y_pos(s["pos_mm"])))
            c.create_line(*pos_pts, fill="#ef6c00", width=2.0)
            c.create_line(*vel_pts, fill="#2e7d32", width=2.0)

    def on_close(self):
        self.closing = True
        self.stop_worker()
        self.root.destroy()


def main():
    root = tk.Tk()
    SuspensionPidTunerApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
