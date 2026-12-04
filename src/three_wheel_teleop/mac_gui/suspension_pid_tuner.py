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
    ("kp", "P (Kp)", 0.0, 80.0, 0.5, 18.0, "mm/s/°"),
    ("ki", "I (Ki)", 0.0, 30.0, 0.1, 0.0, "mm/s/°·s"),
    ("kd", "D (Kd)", 0.0, 20.0, 0.1, 1.0, "mm/s/(°/s)"),
    ("deadband", "Deadband", 0.05, 1.0, 0.01, 0.20, "°"),
]

AI_MODES = [
    "하이브리드 AI (SIMC 추정 + 규칙기반)",
    "규칙 기반 반복 (느림→P↑, 진동→D↑, 오차→I↑)",
    "Tyreus-Luyben (P진동 탐색 → PID)",
]

AI_STRICTNESS = {
    "엄격(양방향 정밀)": {
        "max_os_pct": 5.0,
        "max_os_deg": 0.08,
        "max_osc": 0.5,
        "max_p2p": 0.12,
        "max_rise": 0.42,
        "max_settle": 0.85,
        "min_reach": 0.95,
        "max_ss_err": 0.08,
        "max_chatter": 1.5,
        "push_kp_to": 50.0,
        "verify_both_dirs": True,
    },
    "극한(최고속·무진동)": {
        "max_os_pct": 3.0,
        "max_os_deg": 0.05,
        "max_osc": 0.5,
        "max_p2p": 0.09,
        "max_rise": 0.32,
        "max_settle": 0.68,
        "min_reach": 0.97,
        "max_ss_err": 0.05,
        "max_chatter": 1.0,
        "push_kp_to": 58.0,
        "verify_both_dirs": True,
    },
    "일반(빠른 완료)": {
        "max_os_pct": 10.0,
        "max_os_deg": 0.15,
        "max_osc": 1.0,
        "max_p2p": 0.22,
        "max_rise": 0.58,
        "max_settle": 1.20,
        "min_reach": 0.90,
        "max_ss_err": 0.14,
        "max_chatter": 3.0,
        "push_kp_to": 40.0,
        "verify_both_dirs": False,
    },
}


def analyze_step_response(samples: list[dict], start_tilt: float, target_tilt: float, deadband: float) -> dict:
    """Extract transient, oscillation, chatter, steady-state, and ITAE metrics from a closed-loop step."""
    if not samples:
        return {
            "t_rise": 9.9,
            "reached_frac": 0.0,
            "overshoot_deg": 0.0,
            "overshoot_pct": 0.0,
            "settle_s": 9.9,
            "ss_err": 0.0,
            "ss_err_abs": 9.9,
            "osc_cycles": 0.0,
            "late_p2p": 0.0,
            "vel_chatter": 0.0,
            "pu_est": None,
            "k_est": None,
            "score": 999.0,
        }
    amp = target_tilt - start_tilt
    sign = 1.0 if amp >= 0.0 else -1.0
    abs_amp = max(0.1, abs(amp))
    t0 = samples[0]["t"]
    t_last = samples[-1]["t"]
    dur = max(0.2, t_last - t0)

    t_10 = None
    t_90 = None
    max_progress = -1e9
    last_unsettled = t0
    err_signed_vals = []
    itae = 0.0

    for i, s in enumerate(samples):
        dt = max(0.01, samples[i]["t"] - samples[i - 1]["t"]) if i > 0 else 0.05
        tau = max(0.0, s["t"] - t0)
        prog = (s["tilt"] - start_tilt) * sign
        if prog > max_progress:
            max_progress = prog
        if t_10 is None and prog >= 0.10 * abs_amp:
            t_10 = tau
        if t_90 is None and prog >= 0.90 * abs_amp:
            t_90 = tau
        err = s["tilt"] - target_tilt
        itae += tau * abs(err) * dt
        if abs(err) > max(deadband * 0.9, 0.15):
            last_unsettled = s["t"]
        if tau >= max(0.9, dur * 0.65):
            err_signed_vals.append(err)

    t_rise = (t_90 - t_10) if (t_10 is not None and t_90 is not None) else dur
    reached_frac = max_progress / abs_amp
    overshoot_deg = max(0.0, max_progress - abs_amp)
    overshoot_pct = (overshoot_deg / abs_amp) * 100.0
    settle_s = max(0.0, last_unsettled - t0)
    ss_err_signed = (sum(err_signed_vals) / len(err_signed_vals)) if err_signed_vals else 0.0
    ss_err_abs = (sum(abs(x) for x in err_signed_vals) / len(err_signed_vals)) if err_signed_vals else 0.0

    # Oscillation detection after reaching 70% of step (avoids counting initial ramp)
    after_rise = [s for s in samples if (s["tilt"] - start_tilt) * sign >= 0.70 * abs_amp]
    err_crossings = 0
    crossing_times = []
    prev_e_sign = 0
    for s in after_rise:
        e = s["tilt"] - target_tilt
        sgn = 1 if e > 0.08 else (-1 if e < -0.08 else 0)
        if sgn != 0:
            if prev_e_sign != 0 and sgn != prev_e_sign:
                err_crossings += 1
                crossing_times.append(s["t"])
            prev_e_sign = sgn

    post_peak = [s for s in samples if (s["t"] - t0) >= (t_90 if t_90 is not None else dur * 0.4)]
    rate_reversals = 0
    prev_r_sign = 0
    rate_thresh = max(0.40, 0.30 * abs_amp)
    for s in post_peak:
        r = s["rate"]
        sgn = 1 if r > rate_thresh else (-1 if r < -rate_thresh else 0)
        if sgn != 0:
            if prev_r_sign != 0 and sgn != prev_r_sign:
                rate_reversals += 1
            prev_r_sign = sgn

    osc_cycles = max(err_crossings, rate_reversals) / 2.0
    pu_est = None
    if len(crossing_times) >= 2:
        half_periods = [crossing_times[i] - crossing_times[i - 1] for i in range(1, len(crossing_times))]
        pu_est = round(2.0 * (sum(half_periods) / len(half_periods)), 3)

    late_samples = [s for s in samples if (s["t"] - t0) >= max(1.1, dur * 0.55)]
    late = [s["tilt"] for s in late_samples]
    late_p2p = (max(late) - min(late)) if late else 0.0

    # Motor command velocity chatter in late window
    vel_reversals = 0
    prev_v_sign = 0
    for s in late_samples:
        v = s.get("vel", 0.0)
        sgn = 1 if v > 1.0 else (-1 if v < -1.0 else 0)
        if sgn != 0:
            if prev_v_sign != 0 and sgn != prev_v_sign:
                vel_reversals += 1
            prev_v_sign = sgn
    vel_chatter = vel_reversals / 2.0

    dx = samples[-1]["pos_mm"] - samples[0]["pos_mm"]
    dy = samples[-1]["tilt"] - samples[0]["tilt"]
    k_est = (dy / dx) if abs(dx) >= 1.2 and (dy * dx) > 0 else None

    score = (
        1.4 * itae
        + 3.5 * overshoot_deg
        + 3.0 * osc_cycles
        + 5.0 * ss_err_abs
        + 2.5 * late_p2p
        + 0.8 * settle_s
        + 0.6 * vel_chatter
        + (2.5 if reached_frac < 0.92 else 0.0)
    )
    return {
        "t_rise": round(t_rise, 2),
        "reached_frac": round(reached_frac, 2),
        "overshoot_deg": round(overshoot_deg, 2),
        "overshoot_pct": round(overshoot_pct, 1),
        "settle_s": round(settle_s, 2),
        "ss_err": round(ss_err_signed, 3),
        "ss_err_abs": round(ss_err_abs, 3),
        "osc_cycles": round(osc_cycles, 1),
        "late_p2p": round(late_p2p, 2),
        "vel_chatter": round(vel_chatter, 1),
        "pu_est": pu_est,
        "k_est": round(k_est, 4) if k_est is not None else None,
        "score": round(score, 3),
    }


def choose_safe_step_target(
    pos_mm: float,
    step_mag: float = 1.0,
    prefer_dir: int = 1,
    limits_mm: tuple[float, float] = (-100.0, 100.0),
) -> float:
    """Pick +step_mag or -step_mag while keeping safe margin inside calibrated limits_mm."""
    lo, hi = float(limits_mm[0]), float(limits_mm[1])
    mag = max(0.5, min(2.0, float(step_mag)))
    need_mm = mag / 0.14 + 5.0
    can_pos = (hi - pos_mm) >= need_mm
    can_neg = (pos_mm - lo) >= need_mm
    if prefer_dir >= 0:
        if can_pos:
            return round(mag, 2)
        if can_neg:
            return round(-mag, 2)
    else:
        if can_neg:
            return round(-mag, 2)
        if can_pos:
            return round(mag, 2)
    return round(0.6 if (hi - pos_mm) > (pos_mm - lo) else -0.6, 2)


def compute_simc_pid(k_est: float, t_rise: float, deadband: float) -> dict[str, float]:
    """Skogestad SIMC starting point adapted for velocity-controlled integrating suspension."""
    k_eff = max(0.08, min(0.45, float(k_est)))
    theta = max(0.07, min(0.15, 0.07 + 0.04 * max(0.0, t_rise - 0.5)))
    tau_c = max(0.11, 1.3 * theta)
    kp = max(16.0, min(36.0, 1.0 / (k_eff * (tau_c + theta))))
    kd = max(2.2, min(4.8, kp * 0.11))
    return {
        "kp": round(kp, 2),
        "ki": 0.0,
        "kd": round(kd, 2),
        "deadband": round(deadband, 2),
    }


def compute_tyreus_luyben_pid(ku: float, pu: float, deadband: float) -> dict[str, float]:
    """Tyreus-Luyben tuning rule (conservative integrating-friendly Ki cap)."""
    kp = max(10.0, min(48.0, ku / 2.2))
    pu_c = max(0.20, min(1.8, pu))
    kd = max(1.8, min(8.0, kp * (pu_c / 6.3)))
    ki = max(0.0, min(3.5, kp / max(1.2, 4.0 * pu_c)))
    return {
        "kp": round(kp, 2),
        "ki": round(ki, 2),
        "kd": round(kd, 2),
        "deadband": round(deadband, 2),
    }


def build_k_scan_waypoints(max_deg: float = 3.2, step_deg: float = 0.8) -> list[float]:
    """Build smooth bidirectional tilt waypoints (0 -> -max -> 0 -> +max -> 0) within safe ±3.5° limit."""
    lim = max(1.2, min(3.4, float(max_deg)))
    step = max(0.4, min(1.2, float(step_deg)))
    neg_pts: list[float] = []
    v = -step
    while v >= -lim - 1e-6:
        neg_pts.append(round(v, 2))
        v -= step
    if not neg_pts or abs(neg_pts[-1] + lim) > 0.15:
        neg_pts.append(round(-lim, 2))

    pos_pts: list[float] = []
    v = step
    while v <= lim + 1e-6:
        pos_pts.append(round(v, 2))
        v += step
    if not pos_pts or abs(pos_pts[-1] - lim) > 0.15:
        pos_pts.append(round(lim, 2))

    return [0.0] + neg_pts + list(reversed(neg_pts[:-1])) + [0.0] + pos_pts + list(reversed(pos_pts[:-1])) + [0.0]


def analyze_position_nonlinearity(segments: list[dict]) -> dict:
    """Analyze stroke-position dependence of tilt sensitivity k'(x) = d(tilt)/d(pos_mm)."""
    valid: list[dict] = []
    for seg in segments:
        dx = float(seg["pos1"]) - float(seg["pos0"])
        dy = float(seg["tilt1"]) - float(seg["tilt0"])
        if abs(dx) < 1.2 or (dx * dy) <= 0.0:
            continue
        k_val = dy / dx
        valid.append({
            "pos0": round(float(seg["pos0"]), 2),
            "pos1": round(float(seg["pos1"]), 2),
            "pos_mid": round(0.5 * (float(seg["pos0"]) + float(seg["pos1"])), 2),
            "tilt0": round(float(seg["tilt0"]), 3),
            "tilt1": round(float(seg["tilt1"]), 3),
            "dx": round(dx, 2),
            "dy": round(dy, 3),
            "k": round(k_val, 4),
            "dir": "extend" if dx > 0.0 else "retract",
            "from_target": seg.get("from_target"),
            "to_target": seg.get("to_target"),
        })

    if len(valid) < 2:
        return {
            "valid": False,
            "count": len(valid),
            "segments": valid,
            "reason": "유효 이동 구간이 2개 미만이어서 비선형성 분석이 불가합니다.",
        }

    ks = [s["k"] for s in valid]
    xs = [s["pos_mid"] for s in valid]
    k_mean = sum(ks) / len(ks)
    k_min = min(ks)
    k_max = max(ks)
    nonlin_pct = ((k_max - k_min) / max(1e-6, k_mean)) * 100.0
    pos_min = min(min(s["pos0"], s["pos1"]) for s in valid)
    pos_max = max(max(s["pos0"], s["pos1"]) for s in valid)

    ret_ks = [s["k"] for s in valid if s["dir"] == "retract"]
    ext_ks = [s["k"] for s in valid if s["dir"] == "extend"]
    k_ret = (sum(ret_ks) / len(ret_ks)) if ret_ks else None
    k_ext = (sum(ext_ks) / len(ext_ks)) if ext_ks else None
    hyst_pct = (abs(k_ext - k_ret) / max(1e-6, k_mean) * 100.0) if (k_ret is not None and k_ext is not None) else 0.0

    # Linear trend k(pos) = intercept + slope_per_mm * pos
    x_mean = sum(xs) / len(xs)
    denom = sum((x - x_mean) ** 2 for x in xs)
    slope = (sum((x - x_mean) * (k - k_mean) for x, k in zip(xs, ks)) / denom) if denom > 1e-6 else 0.0
    intercept = k_mean - slope * x_mean
    slope_pct_per_10mm = (slope * 10.0 / max(1e-6, k_mean)) * 100.0

    # Split covered stroke midpoints into 3 zones
    span_lo = min(xs)
    span_hi = max(xs)
    span = max(1.0, span_hi - span_lo)
    zone_names = ("수축(-) 구간", "중앙 구간", "신장(+) 구간")
    zones = []
    for idx, zname in enumerate(zone_names):
        lo = span_lo + (idx / 3.0) * span
        hi = span_lo + ((idx + 1) / 3.0) * span
        pts = [
            s for s in valid
            if (lo <= s["pos_mid"] < hi) or (idx == 2 and lo <= s["pos_mid"] <= hi + 1e-6)
        ]
        if pts:
            zk = sum(p["k"] for p in pts) / len(pts)
            zpos = sum(p["pos_mid"] for p in pts) / len(pts)
            zones.append({
                "label": zname,
                "lo_mm": round(lo, 1),
                "hi_mm": round(hi, 1),
                "pos_mid": round(zpos, 1),
                "k_mean": round(zk, 4),
                "rel_pct": round((zk / max(1e-6, k_mean) - 1.0) * 100.0, 1),
                "n": len(pts),
            })

    if nonlin_pct >= 15.0:
        recommendation = f"비선형 편차 큼({nonlin_pct:.1f}% >= 15%) → 위치별 Gain Scheduling 보정 권장"
    elif nonlin_pct >= 8.0:
        recommendation = f"중간 수준 비선형({nonlin_pct:.1f}%) → Gain Scheduling 적용 시 전구간 응답 균일화 가능"
    else:
        recommendation = f"선형에 가까움({nonlin_pct:.1f}% < 8%) → 단일 PID 게인으로 전구간 안정적"

    return {
        "valid": True,
        "count": len(valid),
        "pos_min": round(pos_min, 2),
        "pos_max": round(pos_max, 2),
        "pos_mean": round(x_mean, 2),
        "k_mean": round(k_mean, 4),
        "k_min": round(k_min, 4),
        "k_max": round(k_max, 4),
        "nonlin_pct": round(nonlin_pct, 1),
        "k_retract": round(k_ret, 4) if k_ret is not None else None,
        "k_extend": round(k_ext, 4) if k_ext is not None else None,
        "hyst_pct": round(hyst_pct, 1),
        "slope_per_mm": round(slope, 6),
        "intercept": round(intercept, 4),
        "slope_pct_per_10mm": round(slope_pct_per_10mm, 1),
        "zones": zones,
        "segments": valid,
        "recommendation": recommendation,
    }


def rule_based_pid_step(
    cur: dict[str, float],
    m: dict,
    step_scale: float = 1.0,
    strict_cfg: dict | None = None,
) -> tuple[dict[str, float], str, bool]:
    """Strict diagnostic IF-THEN PID tuner (rise/settle, overshoot, oscillation, chatter, SS offset, deadband)."""
    cfg = strict_cfg or AI_STRICTNESS["엄격(양방향 정밀)"]
    kp = float(cur["kp"])
    ki = float(cur["ki"])
    kd = float(cur["kd"])
    db = float(cur["deadband"])
    reasons: list[str] = []

    if (
        m["osc_cycles"] >= max(1.5, cfg["max_osc"] * 2.5)
        or m["late_p2p"] >= max(0.22, cfg["max_p2p"] * 1.8)
        or m["overshoot_pct"] >= max(16.0, cfg["max_os_pct"] * 2.8)
    ):
        d_step = max(0.35, min(2.0, 0.85 * step_scale + 0.15 * m["osc_cycles"]))
        kd = min(20.0, kd + d_step)
        reasons.append(f"진동/과오버슈트(진동={m['osc_cycles']}, OS={m['overshoot_pct']:.0f}%) → Kd +{d_step:.2f}")
        if m["osc_cycles"] >= 2.5 or m["overshoot_pct"] >= 26.0 or kd >= 6.0:
            kp_new = max(6.0, kp * (1.0 - 0.16 * step_scale))
            reasons.append(f"Kp {kp:.1f}→{kp_new:.1f} 감쇠")
            kp = kp_new
        if ki > 0.0 and (m["overshoot_pct"] >= 15.0 or m["osc_cycles"] >= 1.5):
            ki_new = max(0.0, ki * 0.65)
            reasons.append(f"Ki {ki:.1f}→{ki_new:.1f} 하향")
            ki = ki_new
    elif m.get("vel_chatter", 0.0) > cfg["max_chatter"] or m["late_p2p"] > cfg["max_p2p"]:
        d_step = 0.40 * step_scale
        kd = min(20.0, kd + d_step)
        reasons.append(f"미세 떨림/채터링(p2p={m['late_p2p']:.2f}°, chat={m.get('vel_chatter',0):.1f}) → Kd +{d_step:.2f}")
        if m.get("vel_chatter", 0.0) >= cfg["max_chatter"] + 1.0 and db < 0.25:
            db = min(0.25, db + 0.02)
            reasons.append(f"DB→{db:.2f}°")
    elif m["overshoot_pct"] > cfg["max_os_pct"] or m["overshoot_deg"] > cfg["max_os_deg"] or m["osc_cycles"] > cfg["max_osc"]:
        d_step = 0.45 * step_scale
        kd = min(20.0, kd + d_step)
        reasons.append(f"오버슈트/반동 초과(OS={m['overshoot_pct']:.1f}%>{cfg['max_os_pct']:.0f}%) → Kd +{d_step:.2f}")
        if m["t_rise"] < 0.38 and m["overshoot_pct"] >= cfg["max_os_pct"] * 1.5:
            kp = max(6.0, kp * (1.0 - 0.08 * step_scale))
            reasons.append(f"Kp → {kp:.1f}")
    elif m["t_rise"] > cfg["max_rise"] or m["settle_s"] > cfg["max_settle"] or m["reached_frac"] < cfg["min_reach"]:
        slow_gap = max(m["t_rise"] - cfg["max_rise"], m["settle_s"] - cfg["max_settle"], 0.0)
        p_gain = 6.5 if (slow_gap > 0.40 or m["reached_frac"] < 0.85) else 4.0
        p_step = p_gain * step_scale
        kp = min(80.0, kp + p_step)
        reasons.append(
            f"응답/정착 부족(상승 {m['t_rise']:.2f}s/{cfg['max_rise']:.2f}s, 정착 {m['settle_s']:.2f}s/{cfg['max_settle']:.2f}s) → Kp +{p_step:.1f}"
        )
        if kp >= 32.0 and kd < 4.5:
            kd_nudge = 0.25 * step_scale
            kd = min(20.0, kd + kd_nudge)
            reasons.append(f"Kd +{kd_nudge:.2f} 동반보강")
    elif m["ss_err_abs"] > cfg["max_ss_err"]:
        min_db = max(0.05, round(cfg["max_ss_err"] * 0.85, 2))
        if db > min_db and m["ss_err_abs"] <= db + 0.04:
            step_db = max(0.02, round((db - min_db) * 0.5, 2))
            db_new = max(min_db, round(db - step_db, 2))
            reasons.append(f"정밀오차 초과({m['ss_err']:+.2f}°>{cfg['max_ss_err']:.2f}°) → DB {db:.2f}→{db_new:.2f}°")
            db = db_new
            if m["ss_err_abs"] > db:
                i_step = min(1.0, max(0.3, m["ss_err_abs"] * 3.0)) * step_scale
                ki = min(15.0, ki + i_step)
                reasons.append(f"Ki +{i_step:.2f}")
        else:
            i_step = min(2.0, max(0.6, m["ss_err_abs"] * 4.5)) * step_scale
            ki = min(15.0, ki + i_step)
            reasons.append(f"정상상태 오차({m['ss_err']:+.2f}°>{cfg['max_ss_err']:.2f}°) → Ki +{i_step:.2f}")
            if db > min_db:
                db = max(min_db, round(db - 0.02, 2))
                reasons.append(f"DB→{db:.2f}°")
    else:
        if (
            m["t_rise"] > cfg["max_rise"] * 0.78
            and kp < cfg["push_kp_to"]
            and m["overshoot_pct"] <= cfg["max_os_pct"] * 0.6
            and m.get("vel_chatter", 0.0) <= 1.0
        ):
            p_step = 3.5 * step_scale
            kp = min(80.0, kp + p_step)
            reasons.append(f"여유 있음(OS {m['overshoot_pct']:.0f}%) → 더 빠른 응답 탐색 Kp +{p_step:.1f}")
        else:
            reasons.append(
                f"엄격 기준 통과(상승 {m['t_rise']:.2f}s, 정착 {m['settle_s']:.2f}s, OS {m['overshoot_pct']:.1f}%, 오차 {m['ss_err_abs']:.2f}°)"
            )
            return {"kp": round(kp, 2), "ki": round(ki, 2), "kd": round(kd, 2), "deadband": round(db, 2)}, "; ".join(reasons), True

    return {"kp": round(kp, 2), "ki": round(ki, 2), "kd": round(kd, 2), "deadband": round(db, 2)}, "; ".join(reasons), False


class SuspensionPidTunerApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("서스펜션 모터 PID 게인 튜닝 프로그램 (Jetson: minseong)")
        self.root.geometry("1260x900")
        self.root.minsize(1060, 780)

        self.proc = None
        self.rx_queue: queue.Queue = queue.Queue()
        self.running = False
        self.flashing = False
        self.closing = False
        self.paused_plot = False

        self.fw_max_speed = 35.2
        self.susp_speed_var = tk.DoubleVar(value=30.0)
        self.last_sent_susp_speed = None
        self.fb_mode_var = tk.StringVar(value="auto")
        self.last_sent_fb_mode = None

        self.auto_limits_var = tk.StringVar(value="여유 스트로크: 자동 측정 (최소 수축 → 수평 이동, 총 200.0 mm)")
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
        self.gs_enabled_var = tk.BooleanVar(value=False)
        self.gs_k_ref_var = tk.DoubleVar(value=0.18)
        self.gs_slope_var = tk.DoubleVar(value=0.0)
        self.gs_pos_ref_var = tk.DoubleVar(value=0.0)
        self.gs_info_var = tk.StringVar(value="비선형 보정(GS): OFF — '위치별 감도(k') 측정' 또는 '최근 측정값 불러오기' 사용")
        self.latest_gs_scale = 1.0
        self.window_sec_var = tk.DoubleVar(value=15.0)
        self.target_entry_var = tk.StringVar(value="0.0")
        self._updating_pid_widgets = False
        self._pid_debounce_id = None
        self._synced_initial_pid = False

        # AI Auto-Tune state
        self.ai_mode_var = tk.StringVar(value=AI_MODES[0])
        self.ai_strict_var = tk.StringVar(value="엄격(양방향 정밀)")
        self.ai_step_deg_var = tk.StringVar(value="1.0")
        self.ai_rounds_var = tk.StringVar(value="30")
        self.ai_auto_save_var = tk.BooleanVar(value=True)
        self.ai_status_var = tk.StringVar(value="AI 대기 중 — 연결 및 PID 제어 상태에서 버튼을 누르세요")
        self.ai_best_var = tk.StringVar(value="최적 기록: 아직 없음")
        self.ai_running = False
        self.ai_ctx = None
        self.kscan_running = False
        self.kscan_ctx = None
        self.measured_nonlinearity = None
        self.show_kscan_popup = True
        self.latest_susp_state: dict = {}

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
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(50, self._tick_rx)
        self.root.after(100, self._redraw_plots)
        self.root.after(100, self._ai_tick)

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
        self.flash_btn = ttk.Button(btn_bar, text="장치 점검 (Pico/IMU)", command=self.check_devices)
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
        cal_box = ttk.LabelFrame(parent, text="1. 서스펜션 상태 및 캘리브레이션 (200mm DC + Pico)")
        cal_box.pack(fill="x", pady=(0, 6))
        ttk.Label(cal_box, textvariable=self.phase_var, font=("AppleGothic", 10, "bold")).pack(anchor="w", padx=8, pady=(4, 2))
        ttk.Label(cal_box, textvariable=self.err_msg_var, foreground="#c62828", font=("AppleGothic", 9, "bold")).pack(anchor="w", padx=8)

        r1 = ttk.Frame(cal_box)
        r1.pack(fill="x", padx=8, pady=2)
        ttk.Label(r1, textvariable=self.auto_limits_var, font=("AppleGothic", 9, "bold"), foreground="#1565c0").pack(side="left", anchor="w")

        r2 = ttk.Frame(cal_box)
        r2.pack(fill="x", padx=8, pady=2)
        ttk.Checkbutton(r2, text="전원 ON 확인", variable=self.motor_power_var).pack(side="left", padx=(0, 8))
        ttk.Radiobutton(r2, text="현재각(°):", variable=self.cal_mode_var, value="measure").pack(side="left")
        ttk.Entry(r2, textvariable=self.current_tilt_var, width=5).pack(side="left", padx=(2, 6))
        ttk.Radiobutton(r2, text="기존 기준 유지", variable=self.cal_mode_var, value="saved").pack(side="left")

        r2b = ttk.Frame(cal_box)
        r2b.pack(fill="x", padx=8, pady=2)
        ttk.Label(r2b, text="위치 피드백:").pack(side="left", padx=(0, 4))
        for val, lbl in (("auto", "자동(AS5600/추정)"), ("encoder", "엔코더"), ("estimated", "추정")):
            ttk.Radiobutton(
                r2b,
                text=lbl,
                variable=self.fb_mode_var,
                value=val,
                command=self._on_fb_mode_change,
            ).pack(side="left", padx=(0, 6))

        r3 = ttk.Frame(cal_box)
        r3.pack(fill="x", padx=8, pady=(4, 6))
        self.cal_btn = ttk.Button(r3, text="자동 캘리브레이션", command=self.send_calibrate, state="disabled")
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
            to=35.2,
            variable=self.susp_speed_var,
            command=lambda *_: self._on_speed_change(),
        ).pack(side="left", fill="x", expand=True, padx=(0, 6))
        for val in (10, 15, 20, 25, 30, 35):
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
        ttk.Button(pid_btn2, text="기본(18/0/1.0)", command=lambda: self._apply_preset(18.0, 0.0, 1.0, 0.20)).pack(side="left", padx=2)
        ttk.Button(pid_btn2, text="안정(14/0/0.8)", command=lambda: self._apply_preset(14.0, 0.0, 0.8, 0.22)).pack(side="left", padx=2)
        ttk.Button(pid_btn2, text="응답(22/0/1.2)", command=lambda: self._apply_preset(22.0, 0.0, 1.2, 0.20)).pack(side="left", padx=2)

        gs_row = ttk.Frame(pid_box)
        gs_row.pack(fill="x", padx=8, pady=(2, 1))
        ttk.Checkbutton(gs_row, text="위치 비선형 보정(Gain Scheduling) 적용", variable=self.gs_enabled_var, command=self._on_gs_toggle).pack(side="left", padx=(0, 8))
        ttk.Button(gs_row, text="최근 측정값 불러오기", command=self._load_latest_nonlinearity).pack(side="left")
        ttk.Label(pid_box, textvariable=self.gs_info_var, foreground="#6a1b9a", font=("AppleGothic", 9, "bold"), wraplength=415).pack(anchor="w", padx=8, pady=(0, 2))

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

        # 5. AI Auto-Tune
        ai_box = ttk.LabelFrame(parent, text="5. AI 자동 PID 튜닝 (원격 스텝 응답 분석 → P/I/D 자동 최적화)")
        ai_box.pack(fill="x", pady=(0, 4))

        ai_r1 = ttk.Frame(ai_box)
        ai_r1.pack(fill="x", padx=8, pady=(4, 2))
        ttk.Label(ai_r1, text="방식:").pack(side="left")
        ttk.Combobox(
            ai_r1,
            textvariable=self.ai_mode_var,
            values=AI_MODES,
            state="readonly",
            width=34,
        ).pack(side="left", fill="x", expand=True, padx=(4, 0))

        ai_r1b = ttk.Frame(ai_box)
        ai_r1b.pack(fill="x", padx=8, pady=2)
        ttk.Label(ai_r1b, text="수렴조건:").pack(side="left")
        ttk.Combobox(
            ai_r1b,
            textvariable=self.ai_strict_var,
            values=list(AI_STRICTNESS.keys()),
            state="readonly",
            width=16,
        ).pack(side="left", padx=(4, 8))
        ttk.Checkbutton(ai_r1b, text="완료 시 자동 저장", variable=self.ai_auto_save_var).pack(side="left")

        ai_r2 = ttk.Frame(ai_box)
        ai_r2.pack(fill="x", padx=8, pady=2)
        ttk.Label(ai_r2, text="스텝폭(°):").pack(side="left")
        ttk.Combobox(ai_r2, textvariable=self.ai_step_deg_var, values=["0.8", "1.0", "1.2", "1.5"], state="readonly", width=5).pack(side="left", padx=(3, 10))
        ttk.Label(ai_r2, text="최대라운드:").pack(side="left")
        ttk.Combobox(ai_r2, textvariable=self.ai_rounds_var, values=["24", "30", "36", "45"], state="readonly", width=4).pack(side="left", padx=(3, 8))

        ai_r3 = ttk.Frame(ai_box)
        ai_r3.pack(fill="x", padx=8, pady=(3, 3))
        self.ai_start_btn = ttk.Button(ai_r3, text="AI 자동 튜닝 시작", command=self.start_ai_tuning, state="disabled")
        self.ai_start_btn.pack(side="left", padx=(0, 5))
        self.kscan_btn = ttk.Button(ai_r3, text="위치별 감도(k') 측정", command=self.start_k_scan, state="disabled")
        self.kscan_btn.pack(side="left", padx=(0, 5))
        self.ai_stop_btn = ttk.Button(ai_r3, text="중단", command=self._stop_active_auto, state="disabled", width=6)
        self.ai_stop_btn.pack(side="left")

        ttk.Label(ai_box, textvariable=self.ai_status_var, font=("AppleGothic", 9, "bold"), foreground="#0d47a1", wraplength=415).pack(anchor="w", padx=8, pady=(1, 1))
        ttk.Label(ai_box, textvariable=self.ai_best_var, font=("Menlo", 9, "bold"), foreground="#2e7d32", wraplength=415).pack(anchor="w", padx=8, pady=(0, 5))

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
        g1_box.pack(fill="both", expand=True, pady=(0, 5))
        self.angle_canvas = tk.Canvas(g1_box, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc", height=215)
        self.angle_canvas.pack(fill="both", expand=True, padx=4, pady=4)

        # Graph 2: Velocity & Position
        g2_box = ttk.LabelFrame(parent, text="그래프 2: 액추에이터 명령 속도 (초록, mm/s) & 위치 (주황, mm)")
        g2_box.pack(fill="both", expand=True, pady=(0, 5))
        self.act_canvas = tk.Canvas(g2_box, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc", height=205)
        self.act_canvas.pack(fill="both", expand=True, padx=4, pady=4)

        # AI Reasoning Log
        ai_log_box = ttk.LabelFrame(parent, text="AI PID 튜닝 판단 로그 (목표각 스텝별 응답 분석 및 게인 변경 이유)")
        ai_log_box.pack(fill="x")
        log_frame = ttk.Frame(ai_log_box)
        log_frame.pack(fill="x", padx=4, pady=4)
        self.ai_log_text = tk.Text(log_frame, height=6, font=("Menlo", 9), wrap="word", state="disabled", bg="#fafafa")
        scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.ai_log_text.yview)
        self.ai_log_text.configure(yscrollcommand=scroll.set)
        self.ai_log_text.pack(side="left", fill="x", expand=True)
        scroll.pack(side="right", fill="y")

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
            self.ai_start_btn,
            self.kscan_btn,
            *self.step_btns,
        ):
            w.config(state=st)
        if not enabled:
            self.ai_stop_btn.config(state="disabled")

    def _set_speed_preset(self, val: float):
        self.susp_speed_var.set(float(val))
        self._on_speed_change()

    def _on_speed_change(self):
        self._update_speed_label()
        self._send_speed_if_needed()

    def _update_speed_label(self):
        sel = round(self.susp_speed_var.get(), 1)
        eff = min(sel, self.fw_max_speed)
        self.spd_label.config(text=f"선택 속도: {sel:.1f} mm/s  |  실제 제한: {eff:.1f} mm/s (DC 상한 {self.fw_max_speed:.1f} mm/s)")

    def _send_speed_if_needed(self, force: bool = False):
        sel = round(self.susp_speed_var.get(), 1)
        if self.running and (force or self.last_sent_susp_speed != sel):
            self.last_sent_susp_speed = sel
            self._write_json({"type": "susp_speed", "max_speed_mm_s": sel})

    def _on_fb_mode_change(self):
        self._send_fb_mode_if_needed()

    def _send_fb_mode_if_needed(self, force: bool = False):
        mode = self.fb_mode_var.get()
        if self.running and (force or self.last_sent_fb_mode != mode):
            self.last_sent_fb_mode = mode
            self._write_json({"type": "susp_feedback", "mode": mode})

    def _get_limits_mm(self) -> tuple[float, float]:
        lims = self.latest_susp_state.get("limits_mm")
        if isinstance(lims, (list, tuple)) and len(lims) == 2:
            try:
                lo, hi = float(lims[0]), float(lims[1])
                if math.isfinite(lo) and math.isfinite(hi) and lo < hi:
                    return lo, hi
            except (TypeError, ValueError):
                pass
        return -100.0, 100.0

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

    def _set_gs_widgets(self, cfg: dict):
        if not isinstance(cfg, dict):
            return
        if "gs_enabled" in cfg:
            self.gs_enabled_var.set(bool(cfg.get("gs_enabled", False)))
        if "gs_k_ref" in cfg:
            self.gs_k_ref_var.set(max(0.05, min(0.50, float(cfg.get("gs_k_ref", 0.18)))))
        if "gs_slope" in cfg:
            self.gs_slope_var.set(max(-0.01, min(0.01, float(cfg.get("gs_slope", 0.0)))))
        if "gs_pos_ref" in cfg:
            self.gs_pos_ref_var.set(max(-180.0, min(180.0, float(cfg.get("gs_pos_ref", 0.0)))))
        self._update_gs_info_label()

    def _current_gs_dict(self) -> dict:
        return {
            "gs_enabled": bool(self.gs_enabled_var.get()),
            "gs_k_ref": round(max(0.05, min(0.50, float(self.gs_k_ref_var.get()))), 4),
            "gs_slope": round(max(-0.01, min(0.01, float(self.gs_slope_var.get()))), 6),
            "gs_pos_ref": round(max(-180.0, min(180.0, float(self.gs_pos_ref_var.get()))), 2),
        }

    def _update_gs_info_label(self):
        gs = self._current_gs_dict()
        if gs["gs_enabled"]:
            pct_10 = (gs["gs_slope"] * 10.0 / max(1e-6, gs["gs_k_ref"])) * 100.0
            scale_txt = f" | 실시간 배율 ×{self.latest_gs_scale:.2f}" if self.running else ""
            self.gs_info_var.set(
                f"GS ON: 기준 k'={gs['gs_k_ref']:.4f}°/mm @ {gs['gs_pos_ref']:+.1f}mm (변화 {pct_10:+.1f}%/10mm){scale_txt}"
            )
        else:
            if abs(gs["gs_slope"]) > 1e-6:
                pct_10 = (gs["gs_slope"] * 10.0 / max(1e-6, gs["gs_k_ref"])) * 100.0
                self.gs_info_var.set(
                    f"GS OFF (준비됨: k'={gs['gs_k_ref']:.4f}°/mm @ {gs['gs_pos_ref']:+.1f}mm, {pct_10:+.1f}%/10mm — 체크 시 적용)"
                )
            else:
                self.gs_info_var.set("비선형 보정(GS): OFF — '위치별 감도(k') 측정' 또는 '최근 측정값 불러오기' 사용")

    def _on_gs_toggle(self):
        self._update_gs_info_label()
        if self.running:
            self.send_pid(save=False)

    def _apply_nonlinearity_to_gs(self, res: dict, apply_live: bool = True, enable: bool = True):
        if not isinstance(res, dict) or not res.get("valid"):
            return False
        k_mean = float(res["k_mean"])
        slope = float(res.get("slope_per_mm", 0.0))
        segs = res.get("segments") or []
        pos_mean = res.get("pos_mean")
        if pos_mean is None:
            pos_mean = (sum(float(s["pos_mid"]) for s in segs) / len(segs)) if segs else 0.0
        self._set_gs_widgets({
            "gs_enabled": bool(enable),
            "gs_k_ref": k_mean,
            "gs_slope": slope,
            "gs_pos_ref": float(pos_mean),
        })
        if apply_live and self.running:
            self.send_pid(save=False)
        return True

    def _load_latest_nonlinearity(self):
        files = sorted(LOG_DIR.glob("nonlinearity_*.json"), reverse=True) if LOG_DIR.exists() else []
        for path in files:
            try:
                res = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            if self._apply_nonlinearity_to_gs(res, apply_live=True, enable=True):
                self.measured_nonlinearity = res
                self._append_ai_log(
                    f"=== 최근 감도 파일 적용({path.name}): k_ref={res['k_mean']:.4f}°/mm @ {self.gs_pos_ref_var.get():+.1f}mm, 기울기={res['slope_pct_per_10mm']:+.1f}%/10mm → GS ON ==="
                )
                return
        self.save_note_var.set("저장된 위치별 감도 측정 파일(nonlinearity_*.json)이 없습니다.")

    def _pull_board_pid(self):
        if hasattr(self, "_last_board_pid") and isinstance(self._last_board_pid, dict):
            self._set_pid_widgets(self._last_board_pid)
            self._set_gs_widgets(self._last_board_pid)
            self.save_note_var.set("현재 보드의 PID/GS 값을 슬라이더로 불러왔습니다.")

    def send_pid(self, save: bool = False, reset_i: bool = False):
        self._pid_debounce_id = None
        if not self.running:
            return
        payload = self._current_pid_dict()
        payload.update(self._current_gs_dict())
        payload["type"] = "susp_pid"
        payload["save"] = bool(save)
        payload["reset_i"] = bool(reset_i)
        self._write_json(payload)
        gs_tag = f", GS={'ON' if payload['gs_enabled'] else 'OFF'}"
        if save:
            self.save_note_var.set(
                f"저장 완료 (pid_config.json): P={payload['kp']:.2f}, I={payload['ki']:.2f}, D={payload['kd']:.2f}, DB={payload['deadband']:.2f}°{gs_tag}"
            )
        elif reset_i:
            self.save_note_var.set("적분(I) 누적값을 0으로 초기화했습니다.")
        else:
            self.save_note_var.set(
                f"테스트 반영됨(미저장): P={payload['kp']:.2f}, I={payload['ki']:.2f}, D={payload['kd']:.2f}, DB={payload['deadband']:.2f}°{gs_tag}"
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
        self.status_var.set("Jetson 서스펜션 단독 연결 중 (Pico + IMU 초기화)...")
        self.err_msg_var.set("")
        self.save_note_var.set("")
        self.start_btn.config(state="disabled")
        self.flash_btn.config(state="disabled")
        self.stop_btn.config(state="normal")
        self._set_controls_enabled(True)
        self.running = True
        self.last_sent_susp_speed = None
        self.last_sent_fb_mode = None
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

    def check_devices(self):
        if self.running or self.flashing:
            return
        self.flashing = True
        self.start_btn.config(state="disabled")
        self.flash_btn.config(state="disabled")
        self.status_var.set("Jetson Pico W / IMU 장치 연결 점검 중...")
        self.err_msg_var.set("")

        def worker():
            res = subprocess.run(
                [
                    "ssh",
                    "-o",
                    "BatchMode=yes",
                    SSH_HOST,
                    "python3 ~/three_wheel_teleop_20261127/suspension_pid_worker.py --check",
                ],
                capture_output=True,
                text=True,
            )
            self.rx_queue.put({
                "type": "check_done",
                "returncode": res.returncode,
                "stdout": res.stdout.strip(),
                "stderr": res.stderr.strip(),
            })

        threading.Thread(target=worker, daemon=True).start()

    def stop_worker(self):
        if self.ai_running:
            self.stop_ai_tuning("워커 정지", restore_target=False)
        if self.kscan_running:
            self.stop_k_scan("워커 정지", restore_target=False)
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
        payload = {
            "type": "susp_calibrate",
            "auto_home": True,
            "motor_power_on_confirmed": bool(self.motor_power_var.get()),
            "physically_level_confirmed": False,
        }
        if self.cal_mode_var.get() == "measure":
            try:
                tilt = float(self.current_tilt_var.get())
                if not math.isfinite(tilt):
                    raise ValueError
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
                self._send_fb_mode_if_needed(force=True)
            elif mtype == "check_done":
                self.flashing = False
                if not self.running:
                    self.start_btn.config(state="normal")
                    self.flash_btn.config(state="normal")
                if msg.get("returncode") == 0:
                    try:
                        info = json.loads(msg.get("stdout", "").splitlines()[-1])
                    except Exception:
                        info = {}
                    pico_p = info.get("pico", info.get("motor", "-"))
                    imu_p = info.get("imu", "-")
                    imu_live = info.get("imu_streaming", False)
                    as_ok = info.get("as5600_ok", False)
                    as_mag = info.get("as5600_mag", 0)
                    imu_msg = "스트리밍 정상" if imu_live else "스트리밍 미수신(IMU 배선/전원 확인)"
                    as_msg = f"AS5600 정상(MAG={as_mag})" if as_ok else "AS5600 미감지"
                    self.status_var.set(f"장치 점검 완료: Pico={pico_p}, IMU={imu_p} ({imu_msg}), {as_msg}")
                    if not imu_live:
                        self.err_msg_var.set("참고: Pico 연결은 정상이나 IMU 각도 데이터가 아직 수신되지 않습니다 (UART1 배선/전원 확인).")
                else:
                    err = msg.get("stderr") or msg.get("stdout") or "장치 점검 실패"
                    self.status_var.set("Pico/IMU 장치 점검 실패")
                    self.err_msg_var.set(err.splitlines()[-1][:140])
            elif mtype == "state":
                s = msg.get("suspension") or {}
                t_rel = msg.get("t")
                if t_rel is None:
                    t_rel = time.monotonic() - self.t0_local
                self._handle_susp_state(s, float(t_rel))
            elif mtype in ("error", "stderr"):
                if self.ai_running:
                    self.stop_ai_tuning("통신 오류로 중단", restore_target=False)
                if self.kscan_running:
                    self.stop_k_scan("통신 오류로 중단", restore_target=False)
                self.status_var.set(f"오류/중단: {msg.get('message', '')}")
                self.running = False
                self.start_btn.config(state="normal")
                self.flash_btn.config(state="normal")
                self.stop_btn.config(state="disabled")
                self._set_controls_enabled(False)
            elif mtype in ("stopped", "eof"):
                if self.running:
                    if self.ai_running:
                        self.stop_ai_tuning("연결 종료됨", restore_target=False)
                    if self.kscan_running:
                        self.stop_k_scan("연결 종료됨", restore_target=False)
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
        self.latest_susp_state = dict(s)
        phase = s.get("phase", "unknown")
        reason = s.get("pause_reason") or ""
        phase_map = {
            "connecting": "연결 중 (Pico/IMU 초기화)",
            "calibration_required": "캘리브레이션 필요 (현재각 입력 후 '자동 캘리브레이션')",
            "homing_ref": "자동 캘리브레이션 1/3 (수평 기준각 측정)",
            "homing_retract": "자동 캘리브레이션 2/3 (최소 위치까지 수축 중)",
            "homing_level": "자동 캘리브레이션 3/3 (수평 이동 및 줄임여유 측정 중)",
            "paused": "준비/정지됨 ('PID 제어 시작' 가능)",
            "maintaining": "PID 수평 제어 가동 중 (ACTIVE)",
            "pausing": "정지 중...",
            "exited": "서스펜션 프로세스 종료됨",
        }
        self.phase_var.set(f"상태: {phase_map.get(phase, phase)}" + (f" — {reason}" if reason else ""))
        cal_err = s.get("calibration_error") or s.get("stop_reason") or ""
        if cal_err:
            self.err_msg_var.set(cal_err)

        board_now = s.get("board")
        lims = s.get("limits_mm")
        if phase == "homing_ref":
            self.auto_limits_var.set("자동 측정 (1/3): 정지 상태 IMU 수평 기준 측정 중...")
        elif phase == "homing_retract":
            self.auto_limits_var.set("자동 측정 (2/3): 최소 위치까지 수축하여 하한 탐색 중...")
        elif phase == "homing_level":
            p_mm = float(board_now.get("pos_mm", 0.0)) if isinstance(board_now, dict) else 0.0
            self.auto_limits_var.set(f"자동 측정 (3/3): 수평(0°) 이동 중 — 측정 줄임여유 {p_mm:.1f} mm")
        elif isinstance(lims, (list, tuple)) and len(lims) == 2 and (
            (isinstance(board_now, dict) and board_now.get("ref") == 1) or phase in ("maintaining", "paused")
        ):
            try:
                lo_v, hi_v = float(lims[0]), float(lims[1])
                self.auto_limits_var.set(
                    f"자동 측정 완료: 줄임여유 {abs(lo_v):.1f} mm  |  늘임여유 {hi_v:.1f} mm (총 {abs(lo_v) + hi_v:.1f} mm)"
                )
            except (TypeError, ValueError):
                pass
        elif phase in ("calibration_required", "connecting"):
            self.auto_limits_var.set("여유 스트로크: 자동 측정 (최소 수축 → 수평 이동, 총 200.0 mm)")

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
                self._set_gs_widgets(pid_gains)

        gs_scale_raw = s.get("gs_scale")
        if isinstance(gs_scale_raw, (int, float)):
            new_gs = float(gs_scale_raw)
            if abs(new_gs - self.latest_gs_scale) >= 0.005:
                self.latest_gs_scale = new_gs
                self._update_gs_info_label()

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
            if isinstance(board, dict):
                pos_mm = float(board["pos_mm"]) if "pos_mm" in board else (board.get("pos", 0) / 160.0)
                fb_src = board.get("fb_source", "-")
                pwm_pct = float(board.get("pwm_pct", 0.0) or 0.0)
            else:
                pos_mm = 0.0
                fb_src = "-"
                pwm_pct = 0.0

            gs_active = bool((pid_gains or {}).get("gs_enabled", self.gs_enabled_var.get()))
            gs_str = f"  |  GS×{self.latest_gs_scale:.2f}" if gs_active else ""
            self.telemetry_main_var.set(
                f"현재각: {tilt:+.2f}°  |  목표각: {target:+.2f}°  |  오차: {err:+.2f}°  |  각속도: {rate:+.2f}°/s"
            )
            self.telemetry_pid_var.set(
                f"P={p_t:+.1f}  I={i_t:+.1f}  D={d_t:+.1f} mm/s  |  속도={vel:+.1f} mm/s  |  위치={pos_mm:+.2f}mm({fb_src}, {pwm_pct:.0f}%){gs_str}"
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
                "wall_t": time.monotonic(),
            }
            self.latest_sample = sample
            if not self.paused_plot:
                self.history.append(sample)
            if self.ai_running and self.ai_ctx and self.ai_ctx.get("state") == "run_step":
                self.ai_ctx["step_samples"].append(sample)
            if self.kscan_running and self.kscan_ctx and self.kscan_ctx.get("state") == "hold_wp":
                self.kscan_ctx["wp_samples"].append(sample)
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

        v_lim = max(15.0, min(35.2, float(self.susp_speed_var.get())), 35.2 if any(abs(s["vel"]) > 20 for s in vis) else 25.0)
        lo_lim, hi_lim = self._get_limits_mm()
        p_min, p_max = lo_lim - 2.0, hi_lim + 2.0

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
            c.create_text(ml - 6, py, text=f"{vv:+.1f}" if abs(vv) == v_lim else f"{vv:+.0f}", anchor="e", font=("Menlo", 8), fill="#2e7d32")

        for idx in range(5):
            pp = lo_lim + (hi_lim - lo_lim) * (idx / 4.0)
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

    def _append_ai_log(self, text: str):
        ts = datetime.now().strftime("%H:%M:%S")
        self.ai_log_text.configure(state="normal")
        self.ai_log_text.insert("end", f"[{ts}] {text}\n")
        self.ai_log_text.see("end")
        self.ai_log_text.configure(state="disabled")

    def _apply_ai_pid_live(self, pid: dict[str, float], save: bool = False, reset_i: bool = True):
        self._set_pid_widgets(pid)
        payload = dict(pid)
        payload.update(self._current_gs_dict())
        payload["type"] = "susp_pid"
        payload["save"] = bool(save)
        payload["reset_i"] = bool(reset_i)
        self._write_json(payload)
        if save:
            self.save_note_var.set(
                f"AI 최적 게인 저장 완료: P={pid['kp']:.2f}, I={pid['ki']:.2f}, D={pid['kd']:.2f}, DB={pid['deadband']:.2f}°"
            )
        else:
            self.save_note_var.set(
                f"AI 테스트 반영: P={pid['kp']:.2f}, I={pid['ki']:.2f}, D={pid['kd']:.2f}, DB={pid['deadband']:.2f}°"
            )

    def _stop_active_auto(self):
        if self.ai_running:
            self.stop_ai_tuning("사용자 중단")
        elif self.kscan_running:
            self.stop_k_scan("사용자 중단")

    def start_ai_tuning(self):
        if not self.running or self.ai_running or self.kscan_running:
            return
        phase = self.latest_susp_state.get("phase", "connecting")
        if phase == "calibration_required":
            self.err_msg_var.set("AI 시작 불가: 먼저 '캘리브레이션 적용'을 완료하세요.")
            return
        if phase not in ("paused", "maintaining"):
            self.err_msg_var.set(f"AI 시작 불가: 현재 상태({phase})에서는 시작할 수 없습니다.")
            return

        mode_str = self.ai_mode_var.get()
        mode_idx = AI_MODES.index(mode_str) if mode_str in AI_MODES else 0
        strict_key = self.ai_strict_var.get()
        strict_cfg = AI_STRICTNESS.get(strict_key, AI_STRICTNESS["엄격(양방향 정밀)"])
        try:
            step_mag = max(0.5, min(2.0, float(self.ai_step_deg_var.get())))
        except ValueError:
            step_mag = 1.0
        try:
            max_rounds = max(3, min(45, int(self.ai_rounds_var.get())))
        except ValueError:
            max_rounds = 30

        init_pid = self._current_pid_dict()
        if mode_idx == 2:
            start_pid = {"kp": 22.0, "ki": 0.0, "kd": 0.5, "deadband": init_pid["deadband"]}
        else:
            start_pid = dict(init_pid)

        self.ai_running = True
        self.ai_start_btn.config(state="disabled")
        self.kscan_btn.config(state="disabled")
        self.ai_stop_btn.config(state="normal")
        self.err_msg_var.set("")
        self.ai_best_var.set("최적 기록: 탐색 진행 중...")

        self.ai_ctx = {
            "mode_idx": mode_idx,
            "mode_str": mode_str,
            "strict_key": strict_key,
            "strict_cfg": strict_cfg,
            "verified_dirs": set(),
            "step_mag": step_mag,
            "max_rounds": max_rounds,
            "round": 1,
            "state": "wait_maintaining" if phase == "paused" else "settle_zero",
            "state_t": time.monotonic(),
            "stable_since": None,
            "cur_pid": start_pid,
            "initial_pid": dict(init_pid),
            "best": None,
            "step_scale": 1.0,
            "prefer_dir": 1,
            "step_target": 0.0,
            "step_start_tilt": 0.0,
            "step_samples": [],
            "tl_phase": "probe" if mode_idx == 2 else "refine",
            "pid_sent_in_settle": False,
        }

        self._append_ai_log(f"=== AI 튜닝 시작: {mode_str} | 조건={strict_key} (스텝 ±{step_mag:.1f}°, 최대 {max_rounds}회) ===")
        if phase == "paused":
            self.ai_status_var.set("AI 준비: 'PID 제어 시작' 명령 전송 중...")
            self._send_cmd("susp_restart")
        else:
            self.ai_status_var.set(f"[R1/{max_rounds}] 0.0° 수평 안정화 중...")
            self._apply_ai_pid_live(start_pid, save=False, reset_i=True)
            self.send_target(0.0)
            self.ai_ctx["pid_sent_in_settle"] = True

    def stop_ai_tuning(self, reason: str = "중단됨", restore_target: bool = True, completed: bool = False):
        ctx = self.ai_ctx
        self.ai_running = False
        self.ai_ctx = None
        if self.running:
            self.ai_start_btn.config(state="normal")
            self.kscan_btn.config(state="normal")
        else:
            self.ai_start_btn.config(state="disabled")
            self.kscan_btn.config(state="disabled")
        self.ai_stop_btn.config(state="disabled")

        if ctx and restore_target and self.running:
            best = ctx.get("best")
            if best is not None:
                best_score, best_pid, best_m, best_r = best
                do_save = bool(completed and self.ai_auto_save_var.get())
                self._apply_ai_pid_live(best_pid, save=do_save, reset_i=True)
                self.ai_best_var.set(
                    f"최적(R{best_r}): P={best_pid['kp']:.2f} I={best_pid['ki']:.2f} D={best_pid['kd']:.2f} DB={best_pid['deadband']:.2f}° (점수={best_score:.2f})"
                )
                self._append_ai_log(
                    f"=== {reason} → 최적 R{best_r} 게인 복원: P={best_pid['kp']:.2f}, I={best_pid['ki']:.2f}, D={best_pid['kd']:.2f}, DB={best_pid['deadband']:.2f}° (상승 {best_m['t_rise']:.2f}s, OS {best_m['overshoot_pct']:.0f}%) ==="
                )
            else:
                self._apply_ai_pid_live(ctx["initial_pid"], save=False, reset_i=True)
                self._append_ai_log(f"=== {reason} → 시작 게인으로 복원 ===")
            if self.latest_susp_state.get("phase") == "maintaining":
                self.send_target(0.0)
        elif ctx:
            self._append_ai_log(f"=== AI 종료: {reason} ===")

        self.ai_status_var.set(f"AI 상태: {reason}")

    def _ai_tick(self):
        if self.ai_running and self.ai_ctx and self.running:
            self._step_ai_machine()
        elif self.kscan_running and self.kscan_ctx and self.running:
            self._step_k_scan()
        if not self.closing:
            self.root.after(100, self._ai_tick)

    def _step_ai_machine(self):
        ctx = self.ai_ctx
        if not ctx:
            return
        now = time.monotonic()
        phase = self.latest_susp_state.get("phase", "unknown")
        sample = getattr(self, "latest_sample", None)

        if ctx["state"] == "wait_maintaining":
            if phase == "maintaining":
                ctx["state"] = "settle_zero"
                ctx["state_t"] = now
                ctx["stable_since"] = None
                ctx["pid_sent_in_settle"] = False
                self._apply_ai_pid_live(ctx["cur_pid"], save=False, reset_i=True)
                self.send_target(0.0)
                ctx["pid_sent_in_settle"] = True
                self.ai_status_var.set(f"[R{ctx['round']}/{ctx['max_rounds']}] 0.0° 수평 안정화 중...")
                return
            if now - ctx["state_t"] > 3.5 or phase in ("calibration_required", "exited"):
                self.stop_ai_tuning("PID 제어 시작 실패/상태 오류")
                return
            return

        if phase != "maintaining":
            self.stop_ai_tuning(f"제어 중단됨 (phase={phase})", restore_target=True)
            return
        if not sample or (now - sample.get("wall_t", now)) > 1.5:
            if now - ctx["state_t"] > 2.5:
                self.stop_ai_tuning("텔레메트리 수신 지연")
            return

        tilt = sample["tilt"]
        rate = sample["rate"]
        pos_mm = sample["pos_mm"]

        # Safety envelope guard
        lo_lim, hi_lim = self._get_limits_mm()
        if abs(tilt) > 5.2:
            self.stop_ai_tuning(f"안전 각도 초과({tilt:+.2f}°) — 즉시 중단")
            return
        if pos_mm <= lo_lim + 2.3 or pos_mm >= hi_lim - 2.3:
            self.stop_ai_tuning(f"액추에이터 행정 한계 근접({pos_mm:+.1f}mm) — 즉시 중단")
            return

        if ctx["state"] == "settle_zero":
            if not ctx["pid_sent_in_settle"]:
                self._apply_ai_pid_live(ctx["cur_pid"], save=False, reset_i=True)
                self.send_target(0.0)
                ctx["pid_sent_in_settle"] = True
            elapsed = now - ctx["state_t"]
            tol = max(0.32, ctx["cur_pid"]["deadband"] + 0.12)
            if abs(tilt) <= tol and abs(rate) <= 0.35:
                if ctx["stable_since"] is None:
                    ctx["stable_since"] = now
            else:
                ctx["stable_since"] = None

            ready_to_step = (ctx["stable_since"] is not None and (now - ctx["stable_since"]) >= 0.40 and elapsed >= 0.60) or elapsed >= 2.6
            if ready_to_step:
                step_tgt = choose_safe_step_target(pos_mm, ctx["step_mag"], ctx["prefer_dir"], limits_mm=(lo_lim, hi_lim))
                ctx["prefer_dir"] = -ctx["prefer_dir"]
                ctx["step_target"] = step_tgt
                ctx["step_start_tilt"] = tilt
                ctx["step_samples"] = []
                ctx["state"] = "run_step"
                ctx["state_t"] = now
                ctx["stable_since"] = None
                self.send_target(step_tgt)
                p = ctx["cur_pid"]
                self.ai_status_var.set(
                    f"[R{ctx['round']}/{ctx['max_rounds']}] 목표 {step_tgt:+.1f}° 스텝 측정 중... (P={p['kp']:.1f} I={p['ki']:.1f} D={p['kd']:.1f})"
                )
            return

        if ctx["state"] == "run_step":
            elapsed = now - ctx["state_t"]
            step_tgt = ctx["step_target"]
            err = tilt - step_tgt
            tol = max(0.22, ctx["cur_pid"]["deadband"] + 0.05)
            if abs(err) <= tol and abs(rate) <= 0.25:
                if ctx["stable_since"] is None:
                    ctx["stable_since"] = now
            else:
                ctx["stable_since"] = None

            settled_early = elapsed >= 2.2 and ctx["stable_since"] is not None and (now - ctx["stable_since"]) >= 0.75
            if elapsed >= 3.2 or settled_early:
                self._evaluate_ai_round()
            else:
                self.ai_status_var.set(
                    f"[R{ctx['round']}/{ctx['max_rounds']}] 목표 {step_tgt:+.1f}° 측정 ({elapsed:.1f}/3.2s) 현재 {tilt:+.2f}°"
                )

    def _evaluate_ai_round(self):
        ctx = self.ai_ctx
        if not ctx:
            return
        r = ctx["round"]
        cur = dict(ctx["cur_pid"])
        m = analyze_step_response(ctx["step_samples"], ctx["step_start_tilt"], ctx["step_target"], cur["deadband"])

        # Track best candidate (exclude Tyreus-Luyben P-only probe rounds)
        score = m["score"]
        is_probe = (ctx["mode_idx"] == 2 and ctx["tl_phase"] == "probe")
        if not is_probe and (ctx["best"] is None or score < ctx["best"][0]):
            ctx["best"] = (score, dict(cur), m, r)
            self.ai_best_var.set(
                f"최적(R{r}): P={cur['kp']:.2f} I={cur['ki']:.2f} D={cur['kd']:.2f} DB={cur['deadband']:.2f}° (점수={score:.2f})"
            )
            improved_tag = " [최고갱신]"
        else:
            improved_tag = ""

        summary = (
            f"R{r} ({ctx['step_target']:+.1f}°) P={cur['kp']:.1f} I={cur['ki']:.1f} D={cur['kd']:.1f} DB={cur['deadband']:.2f} | "
            f"상승={m['t_rise']:.2f}s 정착={m['settle_s']:.2f}s OS={m['overshoot_pct']:.0f}% 진동={m['osc_cycles']} "
            f"채터={m.get('vel_chatter', 0):.1f} 오차={m['ss_err']:+.2f}° 점수={score:.2f}{improved_tag}"
        )

        mode_idx = ctx["mode_idx"]
        done = False
        why = ""
        nxt = dict(cur)

        if mode_idx == 2 and ctx["tl_phase"] == "probe":
            # Tyreus-Luyben P-only oscillation probe
            if m["osc_cycles"] >= 2.0 or m["overshoot_pct"] >= 26.0 or cur["kp"] >= 62.0:
                ku = cur["kp"]
                pu = m["pu_est"] if m["pu_est"] else 0.38
                nxt = compute_tyreus_luyben_pid(ku, pu, cur["deadband"])
                ctx["tl_phase"] = "refine"
                ctx["verified_dirs"] = set()
                why = f"임계진동 추정(Ku≈{ku:.1f}, Pu≈{pu:.2f}s) → Tyreus-Luyben 적용 후 미세조정"
            else:
                nxt["kp"] = min(62.0, round(cur["kp"] + 10.0, 2))
                why = f"TL 탐색: 진동 미달 → P={cur['kp']:.0f}→{nxt['kp']:.0f} 상향"
        else:
            # Hybrid SIMC jump on Round 1 if helpful, otherwise Strict Rule-Based Iterative tuning
            if (
                mode_idx == 0
                and r == 1
                and m["k_est"] is not None
                and m["osc_cycles"] < 1.5
                and m["overshoot_pct"] < 15.0
                and (m["t_rise"] > 0.72 or m["reached_frac"] < 0.88)
            ):
                nxt = compute_simc_pid(m["k_est"], m["t_rise"], cur["deadband"])
                ctx["verified_dirs"] = set()
                why = f"SIMC 모델추정(k'={m['k_est']:.3f}°/mm) → 초기 게인 점프(P={nxt['kp']:.1f}, I={nxt['ki']:.1f}, D={nxt['kd']:.1f})"
            else:
                base_cur = cur
                base_m = m
                same_as_best = (
                    ctx["best"] is not None
                    and all(abs(cur[k] - ctx["best"][1][k]) < 1e-6 for k in cur)
                )
                if not same_as_best and ctx["best"] is not None and score > ctx["best"][0] * 1.35 and r >= 2:
                    ctx["step_scale"] = max(0.45, ctx["step_scale"] * 0.7)
                    base_cur = dict(ctx["best"][1])
                    base_m = dict(ctx["best"][2])
                    ctx["verified_dirs"] = set()
                    why_prefix = f"성능저하(점수 {score:.2f}>{ctx['best'][0]:.2f})→R{ctx['best'][3]} 기반 보폭×{ctx['step_scale']:.2f}; "
                else:
                    why_prefix = ""

                nxt, rule_why, done = rule_based_pid_step(base_cur, base_m, ctx["step_scale"], ctx["strict_cfg"])
                same_as_cur = all(abs(nxt[k] - cur[k]) < 0.01 for k in cur)
                if done:
                    if same_as_cur:
                        if ctx["strict_cfg"].get("verify_both_dirs", False):
                            cur_dir = 1 if ctx["step_target"] >= 0.0 else -1
                            ctx["verified_dirs"].add(cur_dir)
                            if len(ctx["verified_dirs"]) < 2 and r < ctx["max_rounds"]:
                                done = False
                                nxt = dict(cur)
                                ctx["prefer_dir"] = -cur_dir
                                dir_txt = "+방향" if cur_dir > 0 else "-방향"
                                opp_txt = "-방향" if cur_dir > 0 else "+방향"
                                rule_why += f" → 1차({dir_txt}) 엄격 통과! 반대({opp_txt}) 양방향 검증 실행"
                    else:
                        ctx["verified_dirs"] = set()
                        if r < ctx["max_rounds"]:
                            done = False
                            rule_why += " → 최적 후보 게인 재검증 실행"
                else:
                    ctx["verified_dirs"] = set()
                why = why_prefix + rule_why

        self._append_ai_log(f"{summary} → {why}")

        if done or r >= ctx["max_rounds"]:
            if done:
                end_reason = "정밀 양방향 수렴 완료" if ctx["strict_cfg"].get("verify_both_dirs", False) else "엄격 수렴 완료"
            else:
                end_reason = f"최대 라운드({ctx['max_rounds']}회) 완료"
            self.stop_ai_tuning(end_reason, restore_target=True, completed=True)
            return

        ctx["round"] += 1
        ctx["cur_pid"] = nxt
        ctx["state"] = "settle_zero"
        ctx["state_t"] = time.monotonic()
        ctx["stable_since"] = None
        ctx["pid_sent_in_settle"] = False
        self._apply_ai_pid_live(nxt, save=False, reset_i=True)
        self.send_target(0.0)
        ctx["pid_sent_in_settle"] = True
        self.ai_status_var.set(f"[R{ctx['round']}/{ctx['max_rounds']}] 0.0° 수평 복귀 및 다음 게인 준비 중...")

    def start_k_scan(self):
        if not self.running or self.ai_running or self.kscan_running:
            return
        phase = self.latest_susp_state.get("phase", "connecting")
        if phase == "calibration_required":
            self.err_msg_var.set("감도 측정 불가: 먼저 '캘리브레이션 적용'을 완료하세요.")
            return
        if phase not in ("paused", "maintaining"):
            self.err_msg_var.set(f"감도 측정 불가: 현재 상태({phase})에서는 시작할 수 없습니다.")
            return

        waypoints = build_k_scan_waypoints(max_deg=3.2, step_deg=0.8)
        self.kscan_running = True
        self.ai_start_btn.config(state="disabled")
        self.kscan_btn.config(state="disabled")
        self.ai_stop_btn.config(state="normal")
        self.err_msg_var.set("")
        self.ai_best_var.set("감도 측정: 구간별 k'(°/mm) 자동 스캔 진행 중...")

        self.kscan_ctx = {
            "state": "wait_maintaining" if phase == "paused" else "hold_wp",
            "state_t": time.monotonic(),
            "stable_since": None,
            "queue": list(waypoints[1:]),
            "cur_tgt": waypoints[0],
            "total_wps": len(waypoints),
            "done_wps": 0,
            "wp_samples": [],
            "prev_plateau": None,
            "segments": [],
        }

        self._append_ai_log(f"=== 위치별 감도(k'=Δ각도/Δ위치) 자동 스캔 시작 ({len(waypoints)}포인트, 안전범위 ±3.2°) ===")
        if phase == "paused":
            self.ai_status_var.set("감도 스캔 준비: 'PID 제어 시작' 명령 전송 중...")
            self._send_cmd("susp_restart")
        else:
            self.send_target(waypoints[0])
            self.ai_status_var.set(f"[감도 스캔 1/{len(waypoints)}] 기준점 {waypoints[0]:+.1f}° 안정화 중...")

    def stop_k_scan(self, reason: str = "중단됨", restore_target: bool = True):
        ctx = self.kscan_ctx
        self.kscan_running = False
        self.kscan_ctx = None
        if self.running:
            self.ai_start_btn.config(state="normal")
            self.kscan_btn.config(state="normal")
        else:
            self.ai_start_btn.config(state="disabled")
            self.kscan_btn.config(state="disabled")
        self.ai_stop_btn.config(state="disabled")

        if ctx and restore_target and self.running and self.latest_susp_state.get("phase") == "maintaining":
            self.send_target(0.0)
        if ctx:
            self._append_ai_log(f"=== 감도 스캔 종료: {reason} ===")
        self.ai_status_var.set(f"감도 스캔: {reason}")

    def _step_k_scan(self):
        ctx = self.kscan_ctx
        if not ctx:
            return
        now = time.monotonic()
        phase = self.latest_susp_state.get("phase", "unknown")
        sample = getattr(self, "latest_sample", None)

        if ctx["state"] == "wait_maintaining":
            if phase == "maintaining":
                ctx["state"] = "hold_wp"
                ctx["state_t"] = now
                ctx["stable_since"] = None
                ctx["wp_samples"] = []
                self.send_target(ctx["cur_tgt"])
                self.ai_status_var.set(f"[감도 스캔 1/{ctx['total_wps']}] 기준점 {ctx['cur_tgt']:+.1f}° 안정화 중...")
                return
            if now - ctx["state_t"] > 3.5 or phase in ("calibration_required", "exited"):
                self.stop_k_scan("PID 제어 시작 실패/상태 오류")
                return
            return

        if phase != "maintaining":
            self.stop_k_scan(f"제어 중단됨 (phase={phase})", restore_target=True)
            return
        if not sample or (now - sample.get("wall_t", now)) > 1.5:
            if now - ctx["state_t"] > 2.5:
                self.stop_k_scan("텔레메트리 수신 지연")
            return

        tilt = sample["tilt"]
        rate = sample["rate"]
        pos_mm = sample["pos_mm"]

        lo_lim, hi_lim = self._get_limits_mm()
        if abs(tilt) > 5.2:
            self.stop_k_scan(f"안전 각도 초과({tilt:+.2f}°) — 즉시 중단")
            return
        if pos_mm <= lo_lim + 2.3 or pos_mm >= hi_lim - 2.3:
            self.stop_k_scan(f"액추에이터 행정 한계 근접({pos_mm:+.1f}mm) — 즉시 중단")
            return

        elapsed = now - ctx["state_t"]
        tgt = ctx["cur_tgt"]
        db = sample.get("deadband", 0.2)
        tol = max(0.30, db + 0.12)
        if abs(tilt - tgt) <= tol and abs(rate) <= 0.25:
            if ctx["stable_since"] is None:
                ctx["stable_since"] = now
        else:
            ctx["stable_since"] = None

        settled = ctx["stable_since"] is not None and (now - ctx["stable_since"]) >= 0.35 and elapsed >= 0.85
        still_timeout = elapsed >= 2.6 and abs(rate) <= 0.35
        hard_timeout = elapsed >= 3.2
        if not (settled or still_timeout or hard_timeout):
            self.ai_status_var.set(
                f"[감도 스캔 {ctx['done_wps'] + 1}/{ctx['total_wps']}] 목표 {tgt:+.1f}° ({elapsed:.1f}s) 현재={tilt:+.2f}°, 위치={pos_mm:+.1f}mm"
            )
            return

        tail = ctx["wp_samples"][-min(8, len(ctx["wp_samples"])):] if ctx["wp_samples"] else [sample]
        avg_pos = sum(s["pos_mm"] for s in tail) / len(tail)
        avg_tilt = sum(s["tilt"] for s in tail) / len(tail)
        cur_plateau = (tgt, avg_pos, avg_tilt)

        if ctx["prev_plateau"] is not None:
            p_tgt, p_pos, p_tilt = ctx["prev_plateau"]
            seg = {
                "from_target": p_tgt,
                "to_target": tgt,
                "pos0": p_pos,
                "pos1": avg_pos,
                "tilt0": p_tilt,
                "tilt1": avg_tilt,
            }
            ctx["segments"].append(seg)
            dx = avg_pos - p_pos
            dy = avg_tilt - p_tilt
            if abs(dx) >= 1.2 and (dx * dy) > 0.0:
                k_seg = dy / dx
                dir_lbl = "신장+" if dx > 0 else "수축-"
                self._append_ai_log(
                    f"  스캔구간 [{p_pos:+.1f}→{avg_pos:+.1f}mm ({dir_lbl})]: Δx={dx:+.2f}mm, Δθ={dy:+.2f}° → k'={k_seg:.4f}°/mm"
                )

        ctx["prev_plateau"] = cur_plateau
        ctx["done_wps"] += 1

        # Prune remaining waypoints safely if near stroke boundaries or duplicating current target
        while ctx["queue"]:
            nxt_w = ctx["queue"][0]
            need_mm = abs(nxt_w - tgt) / 0.14 + 1.5
            if nxt_w < tgt and (pos_mm - need_mm) <= lo_lim + 3.0:
                skipped = ctx["queue"].pop(0)
                self._append_ai_log(f"  수축 한계 보호({pos_mm:+.1f}mm, 여유부족) → {skipped:+.1f}° 스텝 생략")
                continue
            if nxt_w > tgt and (pos_mm + need_mm) >= hi_lim - 3.0:
                skipped = ctx["queue"].pop(0)
                self._append_ai_log(f"  신장 한계 보호({pos_mm:+.1f}mm, 여유부족) → {skipped:+.1f}° 스텝 생략")
                continue
            if abs(nxt_w - tgt) < 1e-4:
                ctx["queue"].pop(0)
                continue
            break

        if not ctx["queue"]:
            self._finish_k_scan()
            return

        nxt_tgt = ctx["queue"].pop(0)
        ctx["cur_tgt"] = nxt_tgt
        ctx["state_t"] = now
        ctx["stable_since"] = None
        ctx["wp_samples"] = []
        self.send_target(nxt_tgt)
        self.ai_status_var.set(f"[감도 스캔 {ctx['done_wps'] + 1}/{ctx['total_wps']}] 목표 {nxt_tgt:+.1f}° 이동 중...")

    def _finish_k_scan(self):
        ctx = self.kscan_ctx
        if not ctx:
            return
        segments = list(ctx["segments"])
        res = analyze_position_nonlinearity(segments)
        self.measured_nonlinearity = res

        self.kscan_running = False
        self.kscan_ctx = None
        if self.running:
            self.ai_start_btn.config(state="normal")
            self.kscan_btn.config(state="normal")
            if self.latest_susp_state.get("phase") == "maintaining":
                self.send_target(0.0)
        else:
            self.ai_start_btn.config(state="disabled")
            self.kscan_btn.config(state="disabled")
        self.ai_stop_btn.config(state="disabled")

        if not res.get("valid"):
            msg = res.get("reason", "측정 데이터 부족")
            self.ai_status_var.set(f"감도 스캔 실패: {msg}")
            self._append_ai_log(f"=== 감도 스캔 실패: {msg} ===")
            return

        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        json_path = LOG_DIR / f"nonlinearity_{stamp}.json"
        csv_path = LOG_DIR / f"nonlinearity_{stamp}.csv"
        json_path.write_text(json.dumps(res, indent=2, ensure_ascii=False))
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["from_target", "to_target", "pos0_mm", "pos1_mm", "pos_mid_mm", "dx_mm", "dy_deg", "k_deg_per_mm", "dir"])
            for s in res["segments"]:
                w.writerow([s["from_target"], s["to_target"], s["pos0"], s["pos1"], s["pos_mid"], s["dx"], s["dy"], s["k"], s["dir"]])

        summary_line = (
            f"감도 측정({res['pos_min']:+.1f}~{res['pos_max']:+.1f}mm): 평균 {res['k_mean']:.4f}°/mm "
            f"(범위 {res['k_min']:.4f}~{res['k_max']:.4f}, 비선형 ±{res['nonlin_pct']/2:.1f}% / 폭 {res['nonlin_pct']:.1f}%, 히스테리시스 {res['hyst_pct']:.1f}%)"
        )
        self.ai_best_var.set(summary_line)
        self.ai_status_var.set(f"감도 스캔 완료: {res['recommendation']}")
        self._append_ai_log(f"=== {summary_line} ===")
        self._append_ai_log(
            f"  추세: 10mm당 {res['slope_pct_per_10mm']:+.1f}% 변화 | 수축평균={res['k_retract']} | 신장평균={res['k_extend']}"
        )
        for z in res["zones"]:
            self._append_ai_log(
                f"  · {z['label']} ({z['lo_mm']:+.1f}~{z['hi_mm']:+.1f}mm, 중심 {z['pos_mid']:+.1f}mm): "
                f"k'={z['k_mean']:.4f}°/mm (평균대비 {z['rel_pct']:+.1f}%, n={z['n']})"
            )
        self._append_ai_log(f"  판정: {res['recommendation']} | 저장: {csv_path.name}")
        if self._apply_nonlinearity_to_gs(res, apply_live=True, enable=True):
            self._append_ai_log(
                f"  [GS 자동연결] 위치 비선형 보정 ON (기준 k'={self.gs_k_ref_var.get():.4f}°/mm @ {self.gs_pos_ref_var.get():+.1f}mm, "
                f"기울기={res['slope_pct_per_10mm']:+.1f}%/10mm) → 실시간 테스트 반영 완료"
            )

        if self.show_kscan_popup:
            self._show_nonlinearity_popup(res)

    def _show_nonlinearity_popup(self, res: dict):
        win = tk.Toplevel(self.root)
        win.title("위치별 서스펜션 감도 k'(x) 측정 결과")
        win.geometry("680x440")
        hdr = (
            f"측정 범위: {res['pos_min']:+.1f} ~ {res['pos_max']:+.1f} mm  |  "
            f"평균 k' = {res['k_mean']:.4f} °/mm  |  비선형 폭 = {res['nonlin_pct']:.1f}%  |  히스테리시스 = {res['hyst_pct']:.1f}%"
        )
        ttk.Label(win, text=hdr, font=("AppleGothic", 10, "bold")).pack(anchor="w", padx=10, pady=(8, 2))
        ttk.Label(win, text=f"판정: {res['recommendation']}", font=("AppleGothic", 9, "bold"), foreground="#0d47a1").pack(anchor="w", padx=10, pady=(0, 6))

        cv = tk.Canvas(win, bg="#ffffff", highlightthickness=1, highlightbackground="#cccccc")
        cv.pack(fill="both", expand=True, padx=10, pady=(0, 8))

        def draw(_e=None):
            cv.delete("all")
            w = max(360, cv.winfo_width())
            h = max(240, cv.winfo_height())
            ml, mr, mt, mb = 60, 24, 24, 38
            pw = max(20, w - ml - mr)
            ph = max(20, h - mt - mb)
            segs = res["segments"]
            xs = [s["pos_mid"] for s in segs]
            ks = [s["k"] for s in segs]
            x_lo = min(xs) - 2.0
            x_hi = max(xs) + 2.0
            k_lo = max(0.02, min(ks) * 0.85)
            k_hi = max(ks) * 1.15

            def px(xv: float) -> float:
                return ml + ((xv - x_lo) / max(1e-6, x_hi - x_lo)) * pw

            def py(kv: float) -> float:
                return mt + ((k_hi - kv) / max(1e-6, k_hi - k_lo)) * ph

            cv.create_rectangle(ml, mt, ml + pw, mt + ph, outline="#cccccc")
            y_mean = py(res["k_mean"])
            cv.create_line(ml, y_mean, ml + pw, y_mean, fill="#777777", dash=(5, 3))
            cv.create_text(ml + pw - 4, y_mean - 8, text=f"평균 {res['k_mean']:.4f}", anchor="e", font=("Menlo", 8), fill="#555555")

            # Linear trend line
            y_t0 = py(res["intercept"] + res["slope_per_mm"] * x_lo)
            y_t1 = py(res["intercept"] + res["slope_per_mm"] * x_hi)
            cv.create_line(px(x_lo), y_t0, px(x_hi), y_t1, fill="#2e7d32", width=2, dash=(3, 3))

            for idx in range(5):
                frac = idx / 4.0
                kv = k_lo + frac * (k_hi - k_lo)
                yv = py(kv)
                cv.create_line(ml, yv, ml + pw, yv, fill="#f2f2f2")
                cv.create_text(ml - 6, yv, text=f"{kv:.3f}", anchor="e", font=("Menlo", 8))

                xv = x_lo + frac * (x_hi - x_lo)
                xp = px(xv)
                cv.create_line(xp, mt, xp, mt + ph, fill="#f2f2f2")
                cv.create_text(xp, mt + ph + 14, text=f"{xv:+.1f}mm", font=("Menlo", 8))

            for s in segs:
                cx = px(s["pos_mid"])
                cy = py(s["k"])
                col = "#1565c0" if s["dir"] == "retract" else "#ef6c00"
                cv.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=col, outline="")

            cv.create_text(ml + 8, mt + 10, text="파랑: 수축(-) 방향  |  주황: 신장(+) 방향  |  초록점선: 선형 추세", anchor="w", font=("AppleGothic", 8, "bold"))

        cv.bind("<Configure>", draw)
        win.after(60, draw)
        ttk.Button(win, text="닫기", command=win.destroy).pack(pady=(0, 8))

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
