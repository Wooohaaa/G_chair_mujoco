#!/usr/bin/env python3
"""
host_app.py — G_chair 一键上位机（实机链路 / 仿真链路 统一入口）

把整条链路串起来，带 Web 实时监控 + 在线调参：
    GTA5 UDP(25浮点) → MotionPipeline(映射/滤波/IK/限速) → 输出
        --mode real : 串口帧 <255><255>+6×16bit → ESP32-S3 主控 → 电缸
        --mode sim  : MuJoCo 闭环平台（无需硬件）

运行:
  # 实机（接 ESP32 USB 串口）
  ./.venv/bin/python host_app.py --mode real --serial /dev/ttyUSB0
  # 仿真（无硬件）
  ./.venv/bin/python host_app.py --mode sim
  # 无游戏数据先验证界面
  ./.venv/bin/python host_app.py --mode sim --mock

  浏览器: http://localhost:8765   （WebSocket 8766）
"""
import argparse
import asyncio
import glob
import json
import os
import socket
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from motion_pipeline import MotionPipeline
from G_chair_sim.udp_telemetry import UdpTelemetryReceiver
from G_chair_sim.config import TELEMETRY_CHANNELS, SIM

DT = SIM['dt']

ZERO_FILE = os.path.join(HERE, 'output', 'esp32_zero.json')


def load_zero():
    try:
        z = json.load(open(ZERO_FILE))
        if isinstance(z, list) and len(z) == 6:
            return [float(x) for x in z]
    except Exception:
        pass
    return [0.0] * 6


def save_zero(z):
    os.makedirs(os.path.dirname(ZERO_FILE), exist_ok=True)
    json.dump([float(x) for x in z], open(ZERO_FILE, 'w'), indent=2)



# ---------------- 全局状态 ----------------
state = {
    'mode': 'sim', 'connected': False, 't0': time.time(),
    'pose': [0.0] * 6,        # x,y,z(m) + r,p,y(rad)
    'disp_mm': [0.0] * 6,     # 6缸位移
    'speed': [0.0] * 6,
    'lost': 0, 'frames': 0,
    'hw': {'limit': 0, 'enabled': 0, 'watchdog': 0, 'latch': 0, 'frames': 0,
           'cur': [19200] * 6, 'tgt': [19200] * 6,   # 固件回传的实际/目标步数
           'estop': 0},                              # 可选软件急停 GPIO 状态
    'hw_last_status': 0.0,   # 最近一帧状态回传的时间，用于检测主控掉线
    'tele_stale': 0.0,       # 遥测数值停滞时长(秒)，检测游戏暂停/mod卡死
    'params': {},
    'recording': False,
    'manual_disp': None,   # 手动测试：设为 [6缸位移mm] 时绕过映射直接输出
    'recover_from': None,  # 恢复遥测时的起始缸位移，用于限速回接避免跳变
    'zero_mm': load_zero(),  # 逐缸中位偏移(mm)，补偿机械零位不一致
    'homing': False,       # 机械归零模式：暂停 50Hz 二进制帧，允许低速相对点动找底端
    'ramp_target': None,   # 平滑升至中位 / 安全停靠落底的目标位移(mm)
    'ramp_speed': 20.0,    # 软启动/停靠速度 (mm/s)
    'min_bot_mm': -55.0,   # 遥测运行底端软限位(mm)，留余量防撞底报 oL（停靠落底不受此限）
    'max_top_mm': 55.0,    # 顶端软限位(mm)，留充足余量防撞顶触发伺服 oL 过载掉落
    'max_accel': 200.0,    # 遥测缸加速度上限(mm/s^2)，抑制急停/换向电流尖峰防 oL（0=关闭）
}
_state_lock = threading.Lock()
_ser_lock = threading.Lock()
_rec_log = []
_status_log = []   # monitor 模式：记录 ESP32 $ 状态帧


def parse_status_frame(t, hw):
    """解析 `$` 状态帧到 hw 字典，返回 True/False。

    兼容旧固件(15字段)、旧急停版(16字段)与新固件(末字段 `L<mask>` 为限位锁存)。
    数值异常时抛 ValueError，由调用方忽略。
    """
    if not isinstance(t, str) or not t.startswith('$'):
        return False
    parts = t[1:].split(',')
    if len(parts) < 15:
        return False
    # 前 12 字段为 6 轴 current / target 步数；19200 步 = 0mm
    hw['cur'] = [int(x) for x in parts[0:6]]
    hw['tgt'] = [int(x) for x in parts[6:12]]
    hw['limit'] = int(parts[12])
    hw['enabled'] = int(parts[13])
    hw['watchdog'] = int(parts[14])
    # 字段缺失时清零，避免刷回旧固件后旧的锁存/急停告警永久残留
    hw['estop'] = int(parts[15]) if (len(parts) >= 16 and parts[15][:1].isdigit()) else 0
    hw['latch'] = int(parts[-1][1:]) if (len(parts) >= 16
                                         and parts[-1].startswith('L')) else 0
    return True


def zero_telemetry():
    return dict.fromkeys(TELEMETRY_CHANNELS, 0.0)


# ---------------- 串口输出 + 状态回传 ----------------
ser = None
wifi_sock = None
monitor_sock = None
_rx_buf = b''


def send_esp32_text(text):
    """发送文本调试/归零指令到 ESP32（串口或 WiFi UDP）。"""
    payload = (text.strip() + '\n').encode('ascii', 'ignore')
    if monitor_sock is not None:
        monitor_sock.sendto(payload, (state.get('esp32_ip', '192.168.1.50'),
                                      state.get('esp32_udp', 4125)))
    elif wifi_sock is not None:
        wifi_sock.sendto(payload, (state.get('esp32_ip', '192.168.1.50'),
                                   state.get('esp32_udp', 4125)))
    elif ser and ser.is_open:
        with _ser_lock:
            ser.write(payload)
            ser.flush()


NUM_AXES = 6   # 6 缸固定帧长，与固件一致


def build_frame(disp_mm):
    """6缸位移(mm) → <FF FF>+6×uint16 大端帧。

    对输入做最终防线净化：非有限值→0mm，超程→钳位到±95mm，长度不足补中位。
    防止 Web 自定义输入/异常遥测产生 0xFFFF 数据字节（会被误判为帧头）
    或 NaN 导致整型转换异常终止发送线程。
    """
    from G_chair_sim.controller import DualBoardController
    ctl = DualBoardController()
    vals = list(disp_mm)[:NUM_AXES]
    vals += [0.0] * (NUM_AXES - len(vals))
    f = bytearray([255, 255])
    for d in vals:
        x = float(d)
        if not np.isfinite(x):
            x = 0.0
        x = float(np.clip(x, -95.0, 95.0))
        v = int(ctl.board1.displacement_to_flypt_16bit(x))
        f += bytes([(v >> 8) & 0xFF, v & 0xFF])
    return bytes(f)


def wifi_status_rx_loop(port):
    """WiFi 模式：在同一 UDP 端口收 ESP32 的 $ 状态帧（与发送端口共用）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(('0.0.0.0', port))
    except OSError:
        return
    s.settimeout(0.2)
    while True:
        try:
            data, _ = s.recvfrom(2048)
        except socket.timeout:
            continue
        except OSError:
            break
        for line in data.split(b'\n'):
            try:
                t = line.decode('ascii', 'ignore').strip()
                if parse_status_frame(t, state['hw']):
                    with _state_lock:
                        state['hw']['frames'] += 1
                        state['hw_last_status'] = time.time()
                        state['connected'] = True   # 真正收到回传才算连接
                        if state['recording']:
                            _status_log.append(
                                [time.time() - state['t0']] +
                                list(state['hw']['cur']) + list(state['hw']['tgt']) +
                                [state['hw']['limit'], state['hw']['latch'],
                                 state['hw']['estop'], state['hw']['enabled']])
            except (ValueError, IndexError):
                pass


def status_rx_loop(port):
    global _rx_buf
    while port and port.is_open:
        try:
            chunk = port.read(port.in_waiting or 1)
        except Exception:
            break
        if not chunk:
            time.sleep(0.005)
            continue
        _rx_buf += chunk
        while b'\n' in _rx_buf:
            line, _rx_buf = _rx_buf.split(b'\n', 1)
            try:
                s = line.decode('ascii', 'ignore').strip()
                if parse_status_frame(s, state['hw']):
                    with _state_lock:
                        state['hw']['frames'] += 1
                        state['hw_last_status'] = time.time()
            except (ValueError, IndexError):
                pass


# ---------------- 数据链主循环（后台线程） ----------------
def pipeline_loop(args, motion, rx, sim):
    have_signal = False
    _last_sig = None
    _prev_vel = np.zeros(6)
    next_t = time.time()
    with _state_lock:
        state['params'] = motion.get_params()

    while True:
        item = rx.get(max_age=args.stale)
        if item is None:
            if have_signal:
                motion.reset()
                have_signal = False
            _last_sig = None
            with _state_lock:
                state['tele_stale'] = 0.0
            tele = zero_telemetry()
            with _state_lock:
                state['lost'] += 1
        else:
            tele = item[0]
            have_signal = True
            # 检测遥测数值停滞（游戏暂停 / mod 卡死）：运动通道全相同则累加时长
            sig = tuple(round(float(tele.get(k, 0.0)), 4) for k in
                        ('accel_x', 'accel_z', 'accel_y', 'rot_y', 'rot_x', 'rot_z'))
            if sig == _last_sig:
                with _state_lock:
                    state['tele_stale'] += DT
            else:
                with _state_lock:
                    state['tele_stale'] = 0.0
            _last_sig = sig

        # 归零模式：暂停 50Hz 二进制帧，由固件执行 #R/#RA/#S 低速相对点动
        if state.get('homing'):
            with _state_lock:
                if state['hw']['frames'] > 0:
                    cur_mm = [(float(x) - 19200) * 0.005 for x in state['hw']['cur']]
                    state['disp_mm'] = cur_mm
                state['speed'] = [0.0] * 6
                state['frames'] += 1
            next_t += DT
            time.sleep(max(0, next_t - time.time()))
            continue

        # 平滑软启动 / 安全停靠落底：按 ramp_speed (默认 20mm/s) 渐变到目标位姿
        ramp_tgt = state.get('ramp_target')
        if ramp_tgt is not None:
            with _state_lock:
                cur_base = np.array(
                    state['manual_disp'] if state['manual_disp'] is not None else state['disp_mm'],
                    dtype=float)
                tgt_arr = np.array(ramp_tgt, dtype=float)
                step = max(float(state.get('ramp_speed', 20.0)), 1.0) * DT
                delta = tgt_arr - cur_base
                if np.max(np.abs(delta)) <= step:
                    cur_base = tgt_arr
                    state['ramp_target'] = None
                else:
                    cur_base = cur_base + np.sign(delta) * np.minimum(np.abs(delta), step)
                state['manual_disp'] = [float(x) for x in cur_base]

        # 手动姿态测试优先：一旦设置就保持，直到 Web 点"恢复遥测"清空
        manual = state.get('manual_disp')
        if manual is not None:
            disp = np.array(manual, dtype=float)
            pose = np.zeros(6)
        else:
            pose, disp = motion.pose_and_disp(tele, DT)
            # 从手动位姿回接遥测时按限速渐变，避免指令突跳（固件限速只管物理层）
            rec = state.get('recover_from')
            if rec is not None:
                vmax = args.max_speed if args.max_speed > 0 else 110.0
                step = max(vmax, 1.0) * DT
                delta = disp - np.array(rec, dtype=float)
                if np.max(np.abs(delta)) <= step:
                    state['recover_from'] = None
                else:
                    disp = np.array(rec, dtype=float) + np.sign(delta) * np.minimum(
                        np.abs(delta), step)
        top_lim = float(state.get('max_top_mm', 55.0))
        # 正常遥测运动受上下双向软限位 + 加速度限幅保护；手动停靠/回接允许到达 -95mm
        if manual is None and state.get('recover_from') is None:
            bot_lim = float(state.get('min_bot_mm', -55.0))
            lim = np.clip(disp, bot_lim, top_lim)
            max_a = float(state.get('max_accel', 200.0))
            if max_a > 0:
                prev_arr = np.array(state['disp_mm'], dtype=float)
                cur_v = (lim - prev_arr) / DT
                dv_max = max_a * DT
                _prev_vel = _prev_vel + np.clip(cur_v - _prev_vel, -dv_max, dv_max)
                lim = np.clip(prev_arr + _prev_vel * DT, bot_lim, top_lim)
        else:
            _prev_vel = np.zeros(6)
            lim = np.clip(disp, -95.0, top_lim)

        # 实机帧叠加逐缸中位偏移：0mm 遥测 => 机械水平位（各缸零位不同），同时受顶端软限位保护
        bot_real = float(state.get('min_bot_mm', -55.0)) if (manual is None and state.get('recover_from') is None) else -95.0
        real_mm = np.clip(lim + np.array(state['zero_mm']), bot_real, top_lim)
        if args.mode == 'real' and args.output == 'wifi' and wifi_sock is not None:
            wifi_sock.sendto(build_frame(real_mm), (args.esp32_ip, args.esp32_udp))
        elif args.mode == 'real' and ser and ser.is_open:
            with _ser_lock:
                ser.write(build_frame(real_mm))
        elif sim is not None:
            sim.command_displacement(lim, DT)
            sim.step()

        # 缸速
        with _state_lock:
            prev = state['disp_mm']
            speed = [abs(float(lim[i]) - prev[i]) / DT for i in range(6)]
            state['pose'] = [float(x) for x in pose]
            state['disp_mm'] = [float(x) for x in lim]
            state['speed'] = [round(x, 1) for x in speed]
            state['frames'] += 1
            if state['recording']:
                # 固件回传的实际缸位置（步→mm）；无状态帧时记 NaN 避免误判跟踪误差
                if state['hw']['frames'] > 0:
                    cur_mm = [(float(x) - 19200) * 0.005
                              for x in state['hw']['cur']]
                else:
                    cur_mm = [float('nan')] * 6
                _rec_log.append([round(time.time() - state['t0'], 3)] +
                                [float(x) for x in lim] +
                                [float(x) for x in pose] + speed + cur_mm +
                                [float(state['hw']['limit']),
                                 float(state['hw']['latch']),
                                 float(state['hw']['enabled'])])

        next_t += DT
        time.sleep(max(0, next_t - time.time()))


# ---------------- Web 服务 ----------------
async def ws_handler(websocket):
    async def push():
        while True:
            try:
                with _state_lock:
                    snap = dict(state)
                    snap['hw'] = dict(state['hw'])
                    snap['params'] = dict(state['params'])
                    # 主控状态回传年龄（秒）：掉线时不再更新，前端据此告警
                    snap['hw_age'] = (round(time.time() - state['hw_last_status'], 2)
                                      if state['hw_last_status'] > 0 else -1)
                    snap['tele_stale'] = round(state['tele_stale'], 2)
                await websocket.send(json.dumps(snap))
            except Exception:
                break
            await asyncio.sleep(0.05)
    pusher = asyncio.create_task(push())
    try:
        while True:
            try:
                msg = await websocket.recv()
            except Exception:
                break
            try:
                d = json.loads(msg)
            except Exception:
                continue
            cmd = d.get('cmd')
            if cmd == 'esp32_cmd':
                text = str(d.get('text', '')).strip()
                if text:
                    send_esp32_text(text)
            elif cmd == 'homing_jog':
                axis = d.get('axis')
                try:
                    mm = float(d.get('mm', 0.0))
                except (TypeError, ValueError):
                    mm = 0.0
                if np.isfinite(mm) and 0 < abs(mm) <= 220:
                    steps = int(round(mm / 0.005))
                    with _state_lock:
                        state['homing'] = True
                        state['ramp_target'] = None
                    if axis == 'all':
                        send_esp32_text('#RA%d' % steps)
                    elif isinstance(axis, int) and 0 <= axis < 6:
                        send_esp32_text('#R%d,%d' % (axis, steps))
            elif cmd == 'homing_stop':
                with _state_lock:
                    state['homing'] = True
                    state['ramp_target'] = None
                send_esp32_text('#S')
            elif cmd == 'homing_set_bottom':
                send_esp32_text('#Z0')
                with _state_lock:
                    state['homing'] = False
                    state['ramp_target'] = None
                    state['manual_disp'] = [-95.0] * 6
                    state['recover_from'] = None
                    state['hw']['cur'] = [0] * 6
                    state['hw']['tgt'] = [0] * 6
            elif cmd == 'homing_set_center':
                send_esp32_text('#ZM')
                with _state_lock:
                    state['homing'] = False
                    state['ramp_target'] = None
                    state['manual_disp'] = [0.0] * 6
                    state['recover_from'] = None
                    state['hw']['cur'] = [19200] * 6
                    state['hw']['tgt'] = [19200] * 6
            elif cmd == 'set_top_limit':
                try:
                    mm = float(d.get('mm', 55.0))
                except (TypeError, ValueError):
                    mm = 55.0
                if np.isfinite(mm):
                    mm = float(np.clip(mm, 10.0, 95.0))
                    with _state_lock:
                        state['max_top_mm'] = mm
                    send_esp32_text('#TOP%.1f' % mm)
            elif cmd == 'set_safety_limits':
                with _state_lock:
                    if 'top' in d:
                        try:
                            v = float(d['top'])
                            if np.isfinite(v):
                                state['max_top_mm'] = float(np.clip(v, 10.0, 95.0))
                                send_esp32_text('#TOP%.1f' % state['max_top_mm'])
                        except (TypeError, ValueError):
                            pass
                    if 'bot' in d:
                        try:
                            v = float(d['bot'])
                            if np.isfinite(v):
                                state['min_bot_mm'] = float(np.clip(v, -95.0, -10.0))
                        except (TypeError, ValueError):
                            pass
                    if 'accel' in d:
                        try:
                            v = float(d['accel'])
                            if np.isfinite(v):
                                state['max_accel'] = float(np.clip(v, 0.0, 2000.0))
                        except (TypeError, ValueError):
                            pass
            elif cmd == 'homing_exit':
                send_esp32_text('#HX')
                with _state_lock:
                    state['homing'] = False
                    state['ramp_target'] = None
            elif cmd in ('rise_neutral', 'park_bottom'):
                if state.get('homing'):
                    send_esp32_text('#HX')
                target = [0.0] * 6 if cmd == 'rise_neutral' else [-95.0] * 6
                with _state_lock:
                    if state['manual_disp'] is not None:
                        cur_mm = [float(np.clip(x, -95.0, 95.0))
                                  for x in state['manual_disp']]
                    elif state['hw']['frames'] > 0:
                        cur_mm = [float(np.clip((c - 19200) * 0.005, -95.0, 95.0))
                                  for c in state['hw']['cur']]
                    else:
                        cur_mm = list(state['disp_mm'])
                    state['homing'] = False
                    state['manual_disp'] = cur_mm
                    state['ramp_target'] = target
                    state['ramp_speed'] = 20.0
                    state['recover_from'] = None
            elif cmd == 'param':
                with _state_lock:
                    gains = {k: d[k] for k in ('roll', 'pitch', 'yaw', 'sway',
                                               'surge', 'heave') if k in d}
                    p = motion_ref.set_params(lpf=d.get('lpf'), washout=d.get('washout'),
                                              max_speed=d.get('max_speed'), gains=gains)
                    state['params'] = p
                    save_tuning(p)   # 调参自动持久化，重启后保留
            elif cmd == 'record_start':
                _rec_log.clear()
                _status_log.clear()
                with _state_lock:
                    state['recording'] = True
            elif cmd == 'record_stop':
                with _state_lock:
                    state['recording'] = False
                if state['mode'] == 'monitor':
                    save_status_log()
                else:
                    save_log()
            elif cmd == 'reset':
                with _state_lock:
                    motion_ref.reset()
            elif cmd == 'defaults':
                with _state_lock:
                    p = motion_ref.set_params(lpf=0.15, washout=2.5, max_speed=110.0,
                                              gains={'roll': 35.0, 'pitch': 30.0,
                                                     'yaw': 10.0, 'sway': 100.0})
                    state['params'] = p
                    save_tuning(p)
            elif cmd == 'preset':
                name = d.get('name')
                presets = {
                    'neutral': [0] * 6,
                    'heave_up': [0, 0, 30, 0, 0, 0],
                    'heave_dn': [0, 0, -30, 0, 0, 0],
                    'roll_l': [0, 0, 0, 5, 0, 0],
                    'roll_r': [0, 0, 0, -5, 0, 0],
                    'pitch_up': [0, 0, 0, 0, 5, 0],
                    'pitch_dn': [0, 0, 0, 0, -5, 0],
                    'yaw_l': [0, 0, 0, 0, 0, 6],
                    'yaw_r': [0, 0, 0, 0, 0, -6],
                }
                if name in presets:
                    with _state_lock:
                        state['manual_disp'] = presets[name][:]
                        state['recover_from'] = None
            elif cmd == 'manual_mm':
                disp = d.get('disp')
                # Web 自定义输入必须严格校验，否则 null/NaN 会断开 WS 或污染 MuJoCo
                if isinstance(disp, list) and len(disp) == 6:
                    try:
                        vals = [float(x) for x in disp]
                    except (TypeError, ValueError):
                        vals = None
                    if vals is not None and all(np.isfinite(v) and abs(v) <= 95
                                               for v in vals):
                        with _state_lock:
                            state['manual_disp'] = vals
                            state['recover_from'] = None
            elif cmd == 'zero_set':
                z = d.get('zero')
                # 用自定义6缸输入调平后，把这组值存为中位偏移
                if isinstance(z, list) and len(z) == 6:
                    try:
                        vals = [float(x) for x in z]
                    except (TypeError, ValueError):
                        vals = None
                    if vals is not None and all(np.isfinite(v) and abs(v) <= 95
                                               for v in vals):
                        with _state_lock:
                            state['zero_mm'] = vals
                            state['manual_disp'] = None   # 保存后回到新中位，避免叠加跳变
                        save_zero(vals)
                        # 监控模式：同步到 ESP32 RAM；用户点 Web 的"保存零位"再写 NVS
                        if state['mode'] == 'monitor' and monitor_sock is not None:
                            for i, mm in enumerate(vals):
                                steps = int(round(mm / 0.005))
                                monitor_sock.sendto(
                                    ('#Z%d,%d\n' % (i, steps)).encode(),
                                    (state.get('esp32_ip', '192.168.1.50'),
                                     state.get('esp32_udp', 4125)))
            elif cmd in ('estop', 'neutral_all'):
                if state.get('homing'):
                    send_esp32_text('#HX')
                if state['mode'] == 'monitor' and monitor_sock is not None:
                    monitor_sock.sendto(b'#N\n',
                                        (state.get('esp32_ip', '192.168.1.50'),
                                         state.get('esp32_udp', 4125)))
                with _state_lock:
                    state['homing'] = False
                    state['ramp_target'] = None
                    state['manual_disp'] = [0] * 6
                    state['recover_from'] = None
            elif cmd == 'release':
                if state.get('homing'):
                    send_esp32_text('#HX')
                with _state_lock:
                    state['homing'] = False
                    state['ramp_target'] = None
                    if state['manual_disp'] is not None:
                        state['recover_from'] = list(state['manual_disp'])
                    state['manual_disp'] = None
                    motion_ref.reset()   # 丢弃手动期间停滞的滤波/洗出状态
    finally:
        pusher.cancel()


def save_log():
    if not _rec_log:
        return
    # 支持环境变量覆盖输出路径（测试用，避免污染真实日志）
    path = os.environ.get('GCHAIR_LOG_PATH',
                          os.path.join(HERE, 'output', 'host_app_log.csv'))
    out_dir = os.path.dirname(os.path.abspath(path))
    os.makedirs(out_dir, exist_ok=True)
    header = (','.join(['t'] + ['leg%d' % i for i in range(6)] +
                       ['pose%d' % i for i in range(6)] +
                       ['speed%d' % i for i in range(6)] +
                       ['cur%d' % i for i in range(6)] +
                       ['hwlimit', 'hwlatch', 'hwenabled']))
    np.savetxt(path, np.array(_rec_log), delimiter=',', header=header, comments='')
    print('[record] %s (%d rows)' % (path, len(_rec_log)))


def save_status_log():
    """monitor 模式：保存 ESP32 回传的实际/目标步数序列。"""
    if not _status_log:
        return
    path = os.environ.get('GCHAIR_STATUS_LOG',
                          os.path.join(HERE, 'output', 'autonomous_log.csv'))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    hdr = ','.join(['t'] + ['cur%d' % i for i in range(6)] +
                   ['tgt%d' % i for i in range(6)] +
                   ['hwlimit', 'hwlatch', 'hwestop', 'hwenabled'])
    np.savetxt(path, np.array(_status_log), delimiter=',', header=hdr, comments='')
    print('[record] %s (%d rows)' % (path, len(_status_log)))


async def http_handler(reader, writer):
    try:
        req = await asyncio.wait_for(reader.read(2048), timeout=2.0)
        line = req.decode('utf-8', 'ignore').split('\r\n')[0]
        if 'GET /ports' in line:
            body = json.dumps({'ports': sorted(
                glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*') +
                glob.glob('/dev/cu.usbmodem*'))}).encode()
            ctype = 'application/json'
        else:
            with open(os.path.join(HERE, 'host_app.html'), 'rb') as f:
                body = f.read()
            body = body.replace(b"':WS_PORT'",
                                ("':%d'" % (HTTP_PORT + 1)).encode())
            ctype = 'text/html; charset=utf-8'
        writer.write(('HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n'
                      'Access-Control-Allow-Origin: *\r\n\r\n' %
                      (ctype, len(body))).encode())
        writer.write(body)
    except Exception:
        pass
    finally:
        writer.close()


motion_ref = None
HTTP_PORT = 8765
TUNING_FILE = os.path.join(HERE, 'output', 'tuning.json')


def save_tuning(params):
    try:
        os.makedirs(os.path.dirname(TUNING_FILE), exist_ok=True)
        with open(TUNING_FILE, 'w') as f:
            json.dump(params, f, indent=2)
    except Exception as e:
        print('[tuning] 保存失败: %s' % e)


def load_tuning():
    if not os.path.exists(TUNING_FILE):
        return None
    try:
        with open(TUNING_FILE) as f:
            return json.load(f)
    except Exception:
        return None


async def main_async(args):
    global ser, wifi_sock, motion_ref, HTTP_PORT, monitor_sock
    HTTP_PORT = args.port
    with _state_lock:
        state['mode'] = args.mode
    if args.mode == 'monitor':
        monitor_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        status_port = args.status_port or args.esp32_udp
        with _state_lock:
            state['esp32_ip'] = args.esp32_ip
            state['esp32_udp'] = args.esp32_udp
        threading.Thread(target=wifi_status_rx_loop,
                         args=(status_port,), daemon=True).start()
        print('[monitor] 收状态 :%d，指令发往 %s:%d' %
              (status_port, args.esp32_ip, args.esp32_udp))

    if args.output == 'wifi':
        wifi_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        print('[wifi] 输出到 udp://%s:%d' % (args.esp32_ip, args.esp32_udp))
        # WiFi 模式：收状态的本地端口（默认与发帧端口相同，可用 --status-port 分开）
        threading.Thread(target=wifi_status_rx_loop,
                         args=(args.status_port or args.esp32_udp,), daemon=True).start()
        # 未收到状态帧前不算“已连接”，否则死 IP 在 Web 上毫无告警
        with _state_lock:
            state['connected'] = False

    motion_ref = MotionPipeline(lpf_tau=args.lpf, washout_tau=args.washout,
                                max_speed=args.max_speed)
    saved = load_tuning()
    if saved:
        try:
            p = motion_ref.set_params(lpf=saved.get('lpf'), washout=saved.get('washout'),
                                      max_speed=saved.get('max_speed'), gains=saved)
            print('[tuning] 已从 %s 恢复参数: %s' % (os.path.basename(TUNING_FILE), p))
        except (TypeError, ValueError) as e:
            print('[tuning] 参数文件损坏，使用默认值: %s' % e)
    rx = UdpTelemetryReceiver(args.host, args.udp_port)
    rx.start()

    sim = None
    if args.mode == 'sim':
        from G_chair_mujoco.sim import GChairSim
        sim = GChairSim()
        print('[mode] 仿真 (MuJoCo)')

    if args.replay:
        # 从 raw_telemetry.csv 回放真实遥测（25通道），按 50Hz 发到 UDP
        def replay_loop():
            import csv
            path = args.replay
            with open(path) as fh:
                rows = list(csv.DictReader(fh))
            print('[replay] %s (%d 帧)' % (path, len(rows)), flush=True)
            while True:
                for row in rows:
                    payload = ' '.join('%.4f' % float(row.get(k, 0.0))
                                       for k in TELEMETRY_CHANNELS)
                    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    s.sendto(payload.encode(), ('127.0.0.1', args.udp_port))
                    s.close()
                    time.sleep(0.02)
        threading.Thread(target=replay_loop, daemon=True).start()

    elif args.mock:
        # 用测试发送端，本机自环
        from G_chair_sim.udp_sender_test import make_frame
        def mock_loop():
            while True:
                tele = make_frame((time.time() - state['t0']) % 60)
                payload = ' '.join('%.4f' % tele.get(k, 0.0)
                                   for k in TELEMETRY_CHANNELS)
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.sendto(payload.encode(), ('127.0.0.1', args.udp_port))
                s.close()
                time.sleep(0.02)
        threading.Thread(target=mock_loop, daemon=True).start()
        print('[mock] 本机合成遥测')

    if args.mode == 'real' and args.output == 'serial':
        # 实机模式启动默认保持底端停靠 (-95mm)，若检测到固件已在非底端运行则保持当前位置防突跳
        with _state_lock:
            state['manual_disp'] = [-95.0] * 6
            state['disp_mm'] = [-95.0] * 6
        port = args.serial
        if not port:
            ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
            port = ports[0] if ports else None
        if port:
            try:
                import serial as pyserial
                ser = pyserial.Serial(port, baudrate=args.baud, bytesize=8,
                                      parity='N', stopbits=1, timeout=0.1)
                threading.Thread(target=status_rx_loop, args=(ser,), daemon=True).start()
                print('[serial] %s' % port)
                with _state_lock:
                    state['connected'] = True
                # 等首帧状态回传(最多0.5s)同步初始保持位，并立即下发顶端软限位 #TOP
                t_wait = time.time()
                while time.time() - t_wait < 0.5 and state['hw']['frames'] == 0:
                    time.sleep(0.02)
                with _state_lock:
                    if state['hw']['frames'] > 0:
                        top_l = float(state.get('max_top_mm', 55.0))
                        init_mm = [float(np.clip((c - 19200) * 0.005, -95.0, top_l))
                                   for c in state['hw']['cur']]
                        state['manual_disp'] = init_mm
                        state['disp_mm'] = list(init_mm)
                send_esp32_text('#TOP%.1f' % float(state.get('max_top_mm', 55.0)))
            except Exception as e:
                print('[serial] 打开 %s 失败: %s — 继续运行但 Web 会告警未连接' % (port, e))
                ser = None
        else:
            print('[serial] 未找到串口，实机模式将只计算不发送（Web 会告警）')

    threading.Thread(target=pipeline_loop, args=(args, motion_ref, rx, sim),
                     daemon=True).start()

    http_server = await asyncio.start_server(http_handler, '0.0.0.0', args.port)
    import websockets
    ws_server = await websockets.serve(ws_handler, '0.0.0.0', args.port + 1)
    print('上位机就绪: http://localhost:%d (WebSocket :%d)' %
          (args.port, args.port + 1))
    await asyncio.gather(http_server.wait_closed(), ws_server.wait_closed())


def self_check(args):
    """启动自检：依赖/映射/换算/帧格式，打印健康状态。"""
    print('===== 上位机自检 =====')
    ok = True
    try:
        from motion_pipeline import MotionPipeline
        m = MotionPipeline()
        tele = {'accel_x': 0.5, 'accel_z': 0.3, 'accel_y': 0.1,
                'rot_y': 0.4, 'rot_x': 0.0, 'rot_z': 0.0}
        peak = 0.0
        for k in range(60):
            t = dict(tele); t['accel_x'] = 0.6 * np.sin(k * 0.1)
            _, d = m.pose_and_disp(t, 0.02)
            peak = max(peak, np.max(np.abs(d)))
        good = np.all(np.isfinite(d)) and peak <= 95 and peak > 1.0
        print('  映射管线: %s (变化输入峰值位移 %.1fmm)' % ('OK' if good else 'FAIL', peak))
        ok &= good
    except Exception as e:
        print('  映射管线: FAIL (%s)' % e); ok = False
    try:
        frame = build_frame([0] * 6)
        good = len(frame) == 14 and frame[0] == 255 and frame[1] == 255
        print('  指令帧: %s (14字节 FF FF 头)' % ('OK' if good else 'FAIL'))
        ok &= good
    except Exception as e:
        print('  指令帧: FAIL (%s)' % e); ok = False
    if args.mode == 'real':
        ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*') +
                       glob.glob('/dev/cu.usbmodem*'))
        print('  串口设备: %s' % (ports if ports else '未检测到（实机请检查接线）'))
    print('======================')
    return ok


def main():
    ap = argparse.ArgumentParser(description='G_chair 一键上位机')
    ap.add_argument('--mode', choices=['real', 'sim', 'monitor'], default='sim',
                    help='monitor=只接收ESP32状态并发送指令，不驱动遥测')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--udp-port', type=int, default=4124)
    ap.add_argument('--serial', default=None)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--output', choices=['serial', 'wifi'], default='serial',
                    help='实机输出方式: serial=USB串口, wifi=UDP到ESP32')
    ap.add_argument('--esp32-ip', default='192.168.1.50', help='WiFi模式下ESP32的IP')
    ap.add_argument('--esp32-udp', type=int, default=4125, help='WiFi模式下ESP32的UDP端口')
    ap.add_argument('--status-port', type=int, default=0,
                    help='接收ESP32状态的本地端口(默认同--esp32-udp)')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--stale', type=float, default=0.5)
    ap.add_argument('--lpf', type=float, default=0.15)
    ap.add_argument('--washout', type=float, default=2.5)
    ap.add_argument('--max-speed', type=float, default=110.0)
    ap.add_argument('--mock', action='store_true', help='本机合成遥测(无游戏机)')
    ap.add_argument('--replay', default=None,
                    help='从 raw_telemetry.csv 回放真实遥测(循环)')
    ap.add_argument('--check', action='store_true', help='只做启动自检后退出')
    args = ap.parse_args()
    if args.check:
        return 0 if self_check(args) else 1
    if not self_check(args):
        print('自检失败，拒绝启动（安全第一）')
        return 1
    asyncio.run(main_async(args))
    return 0


if __name__ == '__main__':
    main()
