# -*- coding: utf-8 -*-
"""
纯逻辑层: VOFA+ JustFloat 解码 + 阶跃响应指标 + 调参建议。
不依赖 Qt/串口, 可单独单元测试。
"""
import math
import struct

import numpy as np

TAIL = b"\x00\x00\x80\x7f"
CH = 6
FRAME_BYTES = CH * 4 + 4  # 6 个 float + 4 字节帧尾 = 28
SAMPLE_HZ = 200.0
SAMPLE_PERIOD = 1.0 / SAMPLE_HZ

# 通道索引(与 USER/pid_tune.c 的 PidTune_Channel 对应)
C_TAR_ANG, C_ACT_ANG, C_TAR_SPD, C_ACT_SPD, C_CUR, C_ERR = range(6)

STEP_THRESH = 3.0  # 目标跳变超过该值(转子度)判定为一次阶跃
MIN_ANALYSIS_SECONDS = 2.0  # 至少观察2秒，避免把瞬态头部误当稳态
SETTLE_HOLD_SECONDS = 0.50  # 进入误差带后至少持续保持这么久才算整定
OSCILLATION_WINDOW_SECONDS = 1.50  # 跨越多个低频周期，减少2Hz附近状态来回跳变


class FrameTimeline:
    """按遥测采样序号生成时间轴，不受串口 read() 分批方式影响。"""

    def __init__(self, sample_period=SAMPLE_PERIOD):
        self.sample_period = float(sample_period)
        self._next_index = 0

    def take(self, count):
        start = self._next_index
        self._next_index += int(count)
        return [(start + i) * self.sample_period for i in range(int(count))]

    def reset(self):
        self._next_index = 0


def is_protocol_reply(line):
    """过滤二进制遥测里偶然拼出的可打印字符，只保留协议回执。"""
    line = str(line).strip()
    return (line in ("PIDTUNE READY", "ACK", "OK", "ERR")
            or line.startswith("OK ")
            or line.startswith("ERR "))


def decode_justfloat(acc):
    """从 bytearray 里取出所有完整 JustFloat 帧(定长 28 字节)。

    就地消费已解析字节; 返回帧列表, 每帧是一个 float 元组。
    采用"定长对齐 + 帧尾校验"的方式: 只有当第 CH*4 字节处正好是帧尾时才算一帧,
    否则丢 1 字节重新同步。这样即使浮点数据内部偶然出现帧尾字节也不会失步。
    """
    frames = []
    while len(acc) >= FRAME_BYTES:
        if bytes(acc[CH * 4:FRAME_BYTES]) == TAIL:
            try:
                vals = struct.unpack("<%df" % CH, bytes(acc[:CH * 4]))
                frames.append(vals)
            except Exception:
                pass
            del acc[:FRAME_BYTES]
        else:
            del acc[0]  # 失步: 丢 1 字节重新对齐
    return frames


def analyze_step(t, tgt, act, step_thresh=STEP_THRESH):
    """从最近一次阶跃开始计算响应指标。返回 dict 或 None。"""
    if len(t) < 20 or len(t) != len(tgt) or len(t) != len(act):
        return None
    tgt = np.asarray(tgt, dtype=float)
    act = np.asarray(act, dtype=float)
    t = np.asarray(t, dtype=float)
    if (not np.all(np.isfinite(t)) or not np.all(np.isfinite(tgt))
            or not np.all(np.isfinite(act)) or np.any(np.diff(t) <= 0.0)):
        return None

    d = np.abs(np.diff(tgt))
    idxs = np.where(d > step_thresh)[0]
    if len(idxs) == 0:
        return None
    i = int(idxs[-1]) + 1  # 阶跃后第一个采样
    if len(t) - i < 10:
        return None

    y0 = float(np.mean(act[max(0, i - 3):i]))
    tg = float(np.mean(tgt[i:i + 3]))
    amp = tg - y0
    if abs(amp) < 1e-6:
        return None

    seg_t = t[i:] - t[i]
    seg_y = act[i:]
    if seg_t[-1] < MIN_ANALYSIS_SECONDS:
        return None

    # 10% / 90% 上升时间
    y10 = y0 + 0.1 * amp
    y90 = y0 + 0.9 * amp
    t10 = None
    t90 = None
    for k in range(len(seg_y)):
        if t10 is None and ((seg_y[k] - y10) * amp >= 0):
            t10 = seg_t[k]
        if t90 is None and ((seg_y[k] - y90) * amp >= 0):
            t90 = seg_t[k]
            break
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")

    # 超调
    if amp > 0:
        peak = float(np.max(seg_y))
        overshoot = (peak - tg) / amp * 100.0
    else:
        peak = float(np.min(seg_y))
        overshoot = (tg - peak) / (-amp) * 100.0
    overshoot = max(0.0, overshoot)

    # 整定时间: 进入 ±2% 带宽后还须连续保持一段时间。
    band = 0.02 * abs(amp)
    outside = np.where(np.abs(seg_y - tg) > band)[0]
    if len(outside) == 0:
        settled = True
        settle = 0.0
    else:
        inside_from = int(outside[-1]) + 1
        settled = (inside_from < len(seg_t)
                   and (seg_t[-1] - seg_t[inside_from]) >= SETTLE_HOLD_SECONDS)
        settle = float(seg_t[inside_from]) if settled else float("nan")

    # 末段先去掉线性趋势，避免把单调爬升误判成振荡。
    dt = float(np.median(np.diff(seg_t))) if len(seg_t) > 1 else 0.005
    tail_n = max(5, int(0.5 / max(1e-6, dt)))
    tail_n = min(tail_n, len(seg_y))
    tail = seg_y[-tail_n:]
    tail_t = seg_t[-tail_n:]
    tail_x = tail_t - tail_t[0]
    if len(tail) >= 2 and tail_x[-1] > 0.0:
        slope, intercept = np.polyfit(tail_x, tail, 1)
        detrended = tail - (slope * tail_x + intercept)
    else:
        slope = 0.0
        detrended = tail - np.mean(tail)
    tail_mean = float(np.mean(tail))
    ss_err = float(np.mean(tail) - tg)
    jitter_pp = float(np.max(detrended) - np.min(detrended))
    jitter_rms = float(np.std(detrended))
    progress = float((tail_mean - y0) / amp)
    tail_slope_ratio = float(slope / amp)
    dynamic_stable = (abs(tail_slope_ratio) <= 0.01
                      and jitter_rms <= 0.01 * abs(amp))

    # 只看末段目标两侧往返，避免早期衰减振荡被误报为“持续”。
    # 1.5秒可覆盖约3个2Hz周期，比1秒窗更不易因窗口相位导致状态跳变。
    osc_n = min(len(seg_y),
                max(5, int(OSCILLATION_WINDOW_SECONDS / max(1e-6, dt))))
    osc_y = seg_y[-osc_n:]
    osc_t = seg_t[-osc_n:]
    osc_band = 0.02 * abs(amp)
    last_sign = 0
    crossing_times = []
    for k, value in enumerate(osc_y - tg):
        sign = 1 if value > osc_band else (-1 if value < -osc_band else 0)
        if sign == 0:
            continue
        if last_sign != 0 and sign != last_sign:
            crossing_times.append(float(osc_t[k]))
        last_sign = sign
    crossing_count = len(crossing_times)
    if crossing_count >= 4:
        half_period = float(np.median(np.diff(crossing_times)))
        oscillation_hz = 1.0 / (2.0 * half_period) if half_period > 0.0 else float("nan")
    else:
        oscillation_hz = float("nan")

    if progress < -0.05:
        tracking_state = "reverse"
    elif progress < 0.10 and dynamic_stable:
        tracking_state = "no_response"
    elif settled:
        tracking_state = "settled"
    elif crossing_count >= 4:
        tracking_state = "oscillating"
    elif dynamic_stable and abs(1.0 - progress) > 0.05:
        tracking_state = "steady_offset"
    else:
        tracking_state = "moving"

    return {
        "t": float(t[i]),
        "observation": float(seg_t[-1]),
        "y0": y0, "target": tg, "amp": amp,
        "rise": rise, "overshoot": overshoot,
        "settled": settled, "settle": settle,
        "crossing_count": crossing_count, "oscillation_hz": oscillation_hz,
        "tracking_state": tracking_state, "progress": progress,
        "tail_slope_ratio": tail_slope_ratio,
        "ss_err": ss_err, "jitter_pp": jitter_pp, "jitter_rms": jitter_rms,
        "n_tail": tail_n,
    }


def _pid_tuple(values):
    if values is None or len(values) != 3:
        return None
    out = tuple(float(v) for v in values)
    if not all(np.isfinite(v) and v >= 0.0 for v in out):
        return None
    return out


def _response_severity(m):
    amp = max(abs(float(m["amp"])), 1e-9)
    jitter_pp = abs(float(m["jitter_pp"])) / amp
    jitter_rms = abs(float(m["jitter_rms"])) / amp
    overshoot = max(0.0, float(m["overshoot"]))
    if overshoot > 25.0 or jitter_pp > 0.20 or jitter_rms > 0.07:
        return "severe", 0.90
    if overshoot > 15.0 or jitter_pp > 0.10 or jitter_rms > 0.03:
        return "large", 0.93
    if overshoot > 8.0 or jitter_pp > 0.05 or jitter_rms > 0.015:
        return "obvious", 0.95
    if overshoot > 3.0 or jitter_pp > 0.02 or jitter_rms > 0.005:
        return "mild", 0.98
    return "stable", 1.0


def describe_response(m):
    """把阶跃指标转换成可读的波形判断，数值均按阶跃幅值归一化。"""
    if m is None:
        return "尚无可分析的完整阶跃（阶跃后需至少观察2秒）。"
    amp = max(abs(float(m["amp"])), 1e-9)
    overshoot = max(0.0, float(m["overshoot"]))
    pp_pct = abs(float(m["jitter_pp"])) / amp * 100.0
    rms_pct = abs(float(m["jitter_rms"])) / amp * 100.0
    err_pct = abs(float(m["ss_err"])) / amp * 100.0

    if overshoot <= 3.0:
        ov_text = "基本无超调"
    elif overshoot <= 8.0:
        ov_text = "超调轻微"
    elif overshoot <= 15.0:
        ov_text = "超调明显"
    elif overshoot <= 25.0:
        ov_text = "超调较大"
    else:
        ov_text = "超调严重"

    if pp_pct > 20.0 or rms_pct > 7.0:
        wave_text = "末窗波动严重"
    elif pp_pct > 10.0 or rms_pct > 3.0:
        wave_text = "末窗波动较大"
    elif pp_pct > 5.0 or rms_pct > 1.5:
        wave_text = "末窗波动明显"
    elif pp_pct > 2.0 or rms_pct > 0.5:
        wave_text = "末窗有轻微波动"
    else:
        wave_text = "末窗平稳"

    crossings = int(m.get("crossing_count", 0))
    osc_hz = float(m.get("oscillation_hz", float("nan")))
    if crossings >= 4:
        if m.get("settled", False):
            wave_text += "，有衰减振荡后收敛"
        elif np.isfinite(osc_hz):
            wave_text += "，疑似未收敛振荡（约 %.2f Hz）" % osc_hz
        else:
            wave_text += "，疑似未收敛振荡"

    tracking_state = m.get("tracking_state", "")
    if tracking_state == "no_response":
        wave_text += "，实际位置未跟随目标"
    elif tracking_state == "reverse":
        wave_text += "，实际位置方向相反"
    elif tracking_state == "moving":
        wave_text += "，响应仍在单调变化"
    elif tracking_state == "steady_offset":
        wave_text += "，末窗存在固定偏差"

    if m.get("settled", False):
        state = "已整定（约 %.0f ms）" % (float(m["settle"]) * 1000.0)
        err_name = "稳态误差"
    else:
        state = "尚未整定"
        err_name = "末窗平均偏差"

    return ("波形判断：%s；%s；%s。\n"
            "依据：超调 %.1f%%，末窗峰峰为阶跃幅值的 %.1f%%，"
            "RMS 为 %.1f%%，%s为 %.1f%%。"
            % (ov_text, wave_text, state, overshoot, pp_pct, rms_pct,
               err_name, err_pct))


def analyze_drive_window(t, target_speed, actual_speed, current, step_time):
    """统计阶跃后的速度跟踪与限幅占比，供建议文本做可信度保护。"""
    empty = {"speed_saturation": float("nan"),
             "current_saturation": float("nan"),
             "speed_tracking_nrmse": float("nan"),
             "target_speed_reversals": 0,
             "actual_speed_reversals": 0,
             "drive_data_available": False}
    n = min(len(t), len(target_speed), len(actual_speed), len(current))
    if n == 0:
        return empty
    t = np.asarray(t[-n:], dtype=float)
    target_speed = np.asarray(target_speed[-n:], dtype=float)
    actual_speed = np.asarray(actual_speed[-n:], dtype=float)
    current = np.asarray(current[-n:], dtype=float)
    mask = ((t >= float(step_time)) & (t <= float(step_time) + 2.0)
            & np.isfinite(target_speed)
            & np.isfinite(actual_speed) & np.isfinite(current))
    if np.count_nonzero(mask) < 20:
        return empty
    target_speed = target_speed[mask]
    actual_speed = actual_speed[mask]
    current = current[mask]
    speed_saturation = float(np.mean(np.abs(target_speed) >= 950.0))
    current_saturation = float(np.mean(np.abs(current) >= 9000.0))
    speed_scale = max(float(np.max(np.abs(target_speed))), 50.0)
    speed_tracking_nrmse = float(
        np.sqrt(np.mean((target_speed - actual_speed) ** 2)) / speed_scale)

    def reversal_count(values, deadband):
        last_sign = 0
        count = 0
        for value in values:
            sign = 1 if value > deadband else (-1 if value < -deadband else 0)
            if sign == 0:
                continue
            if last_sign != 0 and sign != last_sign:
                count += 1
            last_sign = sign
        return count

    deadband = max(0.10 * max(float(np.max(np.abs(target_speed))),
                              float(np.max(np.abs(actual_speed)))), 20.0)
    return {
        "speed_saturation": speed_saturation,
        "current_saturation": current_saturation,
        "speed_tracking_nrmse": speed_tracking_nrmse,
        "target_speed_reversals": reversal_count(target_speed, deadband),
        "actual_speed_reversals": reversal_count(actual_speed, deadband),
        "drive_data_available": True,
    }


def recommend_pid(m, angle_pid, speed_pid, mm_per_deg=0.008242,
                  angle_speed_limit=1000.0, current_limit=10000.0):
    """给出下一轮保守试调值；一次只改一个环的Kp，永不自动下发。"""
    angle = _pid_tuple(angle_pid)
    speed = _pid_tuple(speed_pid)
    if m is None or angle is None or speed is None:
        return None

    required = (m.get("amp"), m.get("overshoot"), m.get("ss_err"),
                m.get("jitter_pp"), m.get("jitter_rms"))
    if not all(v is not None and np.isfinite(float(v)) for v in required):
        return None

    # 小阶跃同时受角度环速度限幅和“速度误差×速度Kp”电流指令约束。
    # 留20%余量；这里只是试验幅值上限，不是机构行程保护。
    outer_safe_speed = 0.8 * abs(float(angle_speed_limit))
    if speed[0] > 1e-9:
        current_safe_speed = 0.8 * abs(float(current_limit)) / speed[0]
    else:
        current_safe_speed = float("inf")
    safe_speed = min(outer_safe_speed, current_safe_speed)
    raw_mm = (safe_speed * abs(float(mm_per_deg))
              / max(angle[0], 1e-9))
    quantum = 0.05
    test_mm = math.floor(min(1.0, raw_mm) / quantum) * quantum
    if test_mm < quantum:
        test_mm = None
    else:
        test_mm = round(test_mm, 2)

    base = {
        "primary_loop": None,
        "severity": "blocked",
        "angle": angle,
        "speed": speed,
        "test_mm": test_mm,
        "changed": False,
        "blocked": True,
        "source_angle": angle,
        "source_speed": speed,
        "source_step_t": float(m.get("t", float("nan"))),
    }

    state = m.get("tracking_state", "")
    blocked_reason = None
    if state == "no_response":
        blocked_reason = ("实际位置未跟随目标；先检查电机使能、堵转、机械卡滞、"
                          "反馈与方向，当前数据不生成PID数值。")
    elif state == "reverse":
        blocked_reason = ("实际位置向目标反方向运动；先检查电机方向和反馈符号，"
                          "当前数据不生成PID数值。")
    elif state == "moving" and not m.get("settled", False):
        blocked_reason = ("响应仍在单调变化，尚不能区分慢响应与限幅；"
                          "请继续观察或改用更小阶跃。")
    elif state == "steady_offset":
        blocked_reason = ("末窗已平稳但仍有明显偏差；先检查限幅、摩擦和负载，"
                          "不根据单次位置波形自动增加积分。")
    if blocked_reason is not None:
        base["reason"] = blocked_reason
        return base

    speed_sat = float(m.get("speed_saturation", float("nan")))
    current_sat = float(m.get("current_saturation", float("nan")))
    saturated = ((np.isfinite(speed_sat) and speed_sat > 0.10)
                 or (np.isfinite(current_sat) and current_sat > 0.10))

    drive_known = bool(m.get("drive_data_available", False))
    nrmse = float(m.get("speed_tracking_nrmse", float("nan")))
    target_reversals = int(m.get("target_speed_reversals", 0))
    actual_reversals = int(m.get("actual_speed_reversals", 0))
    loop = None
    if drive_known:
        if (target_reversals >= 2
                and actual_reversals <= target_reversals + 2
                and np.isfinite(nrmse) and nrmse <= 0.20):
            loop = "A"
        elif target_reversals <= 1 and actual_reversals >= 3 and nrmse > 0.35:
            loop = "S"
        elif np.isfinite(nrmse) and nrmse <= 0.20:
            loop = "A"

    if loop is None:
        base["reason"] = ("速度内环与角度外环的责任暂时无法可靠区分；"
                          "请先看目标速度与实际速度，当前不填入PID数值。")
        return base

    severity, p_factor = _response_severity(m)
    if p_factor >= 1.0:
        rise = float(m.get("rise", float("nan")))
        if (m.get("settled", False) and np.isfinite(rise) and rise > 0.5
                and not saturated):
            p_factor = 1.05
        else:
            base.update(primary_loop=loop, severity=severity, blocked=False,
                        reason="当前响应无需自动改参，先保持现有PID复测。")
            return base

    # 限幅数据只允许向稳定方向减小增益，绝不据此增加。
    if saturated and p_factor > 1.0:
        base["reason"] = "本次存在明显限幅，禁止根据该波形增加增益；请改用小阶跃。"
        return base

    if loop == "A":
        new_angle = (round(angle[0] * p_factor, 6), angle[1], angle[2])
        new_speed = speed
        reason = ("目标速度也随位置误差往返，而实际速度大致跟随；"
                  "下一轮只调整角度环 Kp。")
    else:
        new_angle = angle
        new_speed = (round(speed[0] * p_factor, 6), speed[1], speed[2])
        reason = ("目标速度较平滑，但实际速度自行往返且跟踪误差较大；"
                  "下一轮只调整速度环 Kp。")

    base.update({
        "primary_loop": loop,
        "severity": severity,
        "angle": new_angle,
        "speed": new_speed,
        "reason": reason,
        "changed": new_angle != angle or new_speed != speed,
        "blocked": False,
    })
    return base


def suggest(m, ang=None, spd=None, mm_per_deg=0.008242):
    """输出波形描述和下一轮保守PID参考；建议不会自动下发。"""
    if m is None:
        return ("尚无可分析的完整阶跃。请用小阶跃测试，并在阶跃后至少等待2秒。\n"
                "只有上电瞬间超调、没有目标阶跃时，先检查目标初始化与PID状态，"
                "不根据该瞬态直接生成数值。\n"
                "建议不会自动下发。")

    lines = ["══ 波形诊断 ══", describe_response(m)]
    speed_sat = float(m.get("speed_saturation", 0.0))
    current_sat = float(m.get("current_saturation", 0.0))
    if speed_sat > 0.10 or current_sat > 0.10:
        lines.append(
            "⚠ 本次存在限幅：速度限幅 %.1f%%，电流指令限幅 %.1f%%；"
            "不能据此计算最优PID，只给保守下一轮试值。"
            % (speed_sat * 100.0, current_sat * 100.0))
    rec = recommend_pid(m, ang, spd, mm_per_deg=mm_per_deg)
    if rec is None:
        lines.append("\n请输入当前角度环 A 和速度环 S 参数后再生成数值参考。")
        lines.append("建议不会自动下发。")
        return "\n".join(lines)

    a0 = _pid_tuple(ang)
    s0 = _pid_tuple(spd)
    if rec.get("blocked", False):
        lines.extend([
            "",
            "══ PID参考已暂停 ══",
            "当前 A：P=%.4f I=%.4f D=%.4f" % a0,
            "当前 S：P=%.4f I=%.4f D=%.4f" % s0,
            "⚠ " + rec["reason"],
            "建议不会自动下发。",
        ])
        return "\n".join(lines)
    ar = rec["angle"]
    sr = rec["speed"]
    lines.extend([
        "",
        "══ PID 下一轮参考（基于输入框当前值）══",
        "当前 A：P=%.4f I=%.4f D=%.4f" % a0,
        "当前 S：P=%.4f I=%.4f D=%.4f" % s0,
        rec["reason"],
    ])
    if rec["changed"]:
        if rec["primary_loop"] == "A":
            lines.append("下一轮参考 A：P=%.4f I=%.4f D=%.4f" % ar)
        else:
            lines.append("下一轮参考 S：P=%.4f I=%.4f D=%.4f" % sr)
    else:
        lines.append("下一轮保持现有参数，不建议改变。")
    if rec["test_mm"] is None:
        lines.append("⚠ 当前Kp下安全测试步长小于0.05mm，暂不建议自动给阶跃值。")
    else:
        lines.append(
            "建议小阶跃：D %.2f mm（按当前k、速度限幅和电流指令余量估算）；"
            "不要用10mm大阶跃做精调。" % rec["test_mm"])
    lines.extend([
        "每轮只改一个环、一个主参数；参考值只会填入输入框，不会自动下发。",
        "若超调只发生在上电瞬间，先检查目标角是否锁到当前反馈并复位PID状态；"
        "失控时应硬件急停/断电，H只是有源保持。",
    ])
    return "\n".join(lines)
