#!/usr/bin/env python3
"""One-click Quest VR -> Heavy Arm simulator launcher & status manager.

Orchestrates the full local VR teleop stack without modifying Quest files:
  1. Quest 3 / 3S ADB detection + non-destructive `adb reverse --no-rebind`
     (optionally brings existing `com.Xigbee.FrankaBot` to foreground)
  2. `quest-tracker-hub` (tcp://127.0.0.1:8130 + calibration UI :8766)
  3. `stage2-virtual-gripper` mapper (http://127.0.0.1:8767/api/state)
  4. `tools/vr_heavy_bridge.py` -> Mac (`127.0.0.1:8765`) or Lenovo (`10.209.84.51:8765`)
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
VR_ROOT = Path('/Users/jin/Documents/ChatGPT/VR')
STAGE2_REPO = VR_ROOT / 'stage2-repo-20261001'
STAGE2_VENV = STAGE2_REPO / 'venv' / 'bin'
STAGE2_GRIPPER = VR_ROOT / 'stage2-virtual-gripper-20261001'
DEFAULT_CALIBRATION = STAGE2_REPO / 'calibrations' / 'rm_lab_20261001.json'
SIM_PYTHON = ROOT / '.venv-Darwin' / 'bin' / 'python'
BRIDGE_SCRIPT = ROOT / 'tools' / 'vr_heavy_bridge.py'

STATE_DIR = Path.home() / 'Library' / 'Application Support' / 'NYUSH-RM-Sim'
LOG_DIR = STATE_DIR / 'logs'
PID_FILE = STATE_DIR / 'vr-stack.pids.json'
MAC_KEY_FILE = STATE_DIR / 'lan.key'
LENOVO_ALIAS = os.getenv('RM_SIM_LENOVO_SSH', 'lenovo-ubuntu')
LENOVO_HOST = os.getenv('RM_SIM_LENOVO_HOST', '10.209.84.51')

QUEST_REVERSE_PORTS = (8087, 8095, 8100, 8105, 8110, 8125, 8126, 8127, 10505, 15001)
FRANKABOT_PKG = 'com.Xigbee.FrankaBot'


def find_adb():
    candidates = [
        Path.home() / '.local' / 'share' / 'quest-tools' / 'platform-tools' / 'adb',
        Path('/opt/homebrew/bin/adb'),
        Path('/usr/local/bin/adb'),
        Path.home() / 'Library' / 'Android' / 'sdk' / 'platform-tools' / 'adb',
    ]
    which = shutil.which('adb')
    if which:
        candidates.insert(0, Path(which))
    for path in candidates:
        if path.is_file() and os.access(path, os.X_OK):
            return str(path)
    return None


def port_open(port, host='127.0.0.1'):
    try:
        with socket.create_connection((host, port), timeout=0.4):
            return True
    except OSError:
        return False


def wait_port(port, timeout=6.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if port_open(port):
            return True
        time.sleep(0.15)
    return False


def read_room_key(target):
    if target == 'mac':
        return MAC_KEY_FILE.read_text(encoding='utf8').strip()
    out = subprocess.check_output(
        ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3', LENOVO_ALIAS, 'cat ~/.config/rm-sim/lan.key'],
        stderr=subprocess.DEVNULL,
        text=True,
        timeout=5,
    ).strip()
    return out


def sim_url_for(target, port=8765):
    return f'http://127.0.0.1:{port}' if target == 'mac' else f'http://{LENOVO_HOST}:{port}'


def adb_status(adb):
    if not adb:
        return {'found': False, 'state': 'no_adb', 'serial': None, 'model': None, 'reverse_ok': False, 'app_pid': None}
    out = subprocess.check_output([adb, 'devices', '-l'], stderr=subprocess.STDOUT, text=True, timeout=5)
    serial = state = model = None
    for line in out.splitlines()[1:]:
        parts = line.split()
        if len(parts) >= 2:
            serial, state = parts[0], parts[1]
            for token in parts[2:]:
                if token.startswith('model:'):
                    model = token.split(':', 1)[1]
            break
    reverse_ok = False
    app_pid = None
    if state == 'device':
        rev = subprocess.check_output([adb, 'reverse', '--list'], stderr=subprocess.DEVNULL, text=True, timeout=4)
        mapped = {int(tok.split(':', 1)[1]) for line in rev.splitlines() for tok in line.split() if tok.startswith('tcp:')}
        reverse_ok = all(p in mapped for p in QUEST_REVERSE_PORTS)
        pid_out = subprocess.run([adb, 'shell', 'pidof', FRANKABOT_PKG], capture_output=True, text=True, timeout=4)
        app_pid = pid_out.stdout.strip() or None
    return {'found': True, 'state': state or 'disconnected', 'serial': serial, 'model': model,
            'reverse_ok': reverse_ok, 'app_pid': app_pid}


def setup_quest_adb(adb, wait_auth_sec=30, launch_app=True):
    if not adb:
        raise RuntimeError('未找到 adb（请确认 ~/.local/share/quest-tools/platform-tools/adb 存在）')
    deadline = time.monotonic() + wait_auth_sec
    warned = False
    while True:
        st = adb_status(adb)
        if st['state'] == 'device':
            break
        if time.monotonic() >= deadline:
            if st['state'] == 'unauthorized':
                raise RuntimeError('Quest 仍处于 unauthorized，请先在头显内点「允许 USB 调试」后重试')
            raise RuntimeError('未检测到通过 USB 连接的 Quest 设备')
        if not warned:
            msg = ('检测到 Quest，请在头显弹窗点击「允许 USB 调试」…'
                   if st['state'] == 'unauthorized' else '等待 Quest USB 连接…')
            print(msg, flush=True)
            warned = True
        time.sleep(1.0)

    # Non-destructive port mapping only; preserves existing mappings & Quest files.
    for port in QUEST_REVERSE_PORTS:
        subprocess.run([adb, 'reverse', '--no-rebind', f'tcp:{port}', f'tcp:{port}'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=4)

    if launch_app and not st['app_pid']:
        res = subprocess.run(
            [adb, 'shell', 'cmd', 'package', 'resolve-activity', '--brief', FRANKABOT_PKG],
            capture_output=True, text=True, timeout=5,
        )
        act = (res.stdout.strip().splitlines() or [''])[-1].strip()
        if '/' in act:
            subprocess.run([adb, 'shell', 'am', 'start', '-n', act],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=5)
    return adb_status(adb)


def load_pids():
    try:
        return json.loads(PID_FILE.read_text(encoding='utf8'))
    except Exception:
        return {}


def save_pids(data):
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    PID_FILE.write_text(json.dumps(data, indent=2), encoding='utf8')


def pid_alive(pid):
    if not isinstance(pid, int) or pid <= 0:
        return False
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def stop_bridge_processes():
    """Stop any running vr_heavy_bridge.py so we can cleanly switch seat/target."""
    subprocess.run(['pkill', '-f', 'tools/vr_heavy_bridge.py'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    time.sleep(0.3)


def stop_all():
    pids = load_pids()
    for name, pid in pids.items():
        if pid_alive(pid):
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
    for pattern in ('tools/vr_heavy_bridge.py', 'stage2-virtual-gripper-20261001/server.py', 'quest-tracker-hub'):
        subprocess.run(['pkill', '-f', pattern], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
    save_pids({})
    print('已停止所有 VR 桥接与追踪服务（仿真主服务 :8765 保持运行）。')


def spawn_bg(cmd, log_name, cwd=None, env=None):
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOG_DIR / log_name
    fh = open(log_path, 'ab')
    proc = subprocess.Popen(
        cmd, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
        stdout=fh, stderr=subprocess.STDOUT, start_new_session=True,
    )
    fh.close()
    return proc.pid, log_path


def mapper_state():
    try:
        with urllib.request.urlopen('http://127.0.0.1:8767/api/state', timeout=1.5) as resp:
            return json.loads(resp.read().decode('utf8'))
    except Exception:
        return None


def cmd_status():
    adb = find_adb()
    q = adb_status(adb)
    print('\n=== Heavy VR 控制链路状态 ===')
    if q['state'] == 'device':
        print(f"1. Quest 设备      : ✅ {q['model'] or 'Quest'} ({q['serial']}) | 端口映射 {'✅ 10/10' if q['reverse_ok'] else '⚠️ 不完整'} | FrankaBot {'✅ PID ' + q['app_pid'] if q['app_pid'] else '⚠️ 未在前台'}")
    else:
        print(f"1. Quest 设备      : ⚠️ {q['state']} ({q['serial'] or '无USB'})")
    print(f"2. Tracker Hub     : {'✅ 在线 (8130 / 8766)' if port_open(8130) and port_open(8766) else '⚠️ 未运行'}")
    m = mapper_state()
    if m is not None:
        print(f"3. 虚拟夹爪 (:8767): ✅ 在线 | count={m.get('count')} | gate_open={m.get('gate_open')} | following={m.get('following')} | {m.get('reason')}")
    else:
        print('3. 虚拟夹爪 (:8767): ⚠️ 未运行')
    ps_out = subprocess.run(['ps', '-eo', 'pid=,args='], capture_output=True, text=True)
    lines = [
        ln.strip() for ln in ps_out.stdout.splitlines()
        if 'tools/vr_heavy_bridge.py' in ln and 'ps -eo' not in ln
    ]
    if lines:
        pid_str, _, cmd_str = lines[0].partition(' ')
        idx = cmd_str.find('vr_heavy_bridge.py')
        summary = cmd_str[idx:] if idx >= 0 else cmd_str
        print(f'4. 仿真 VR 桥接    : ✅ 运行中 (PID {pid_str} | {summary})')
    else:
        print('4. 仿真 VR 桥接    : ⚠️ 未运行')
    print()


def has_pyzmq():
    r = subprocess.run([str(SIM_PYTHON), '-c', 'import zmq'], capture_output=True)
    return r.returncode == 0


def cmd_up(args):
    pids = load_pids()
    adb = find_adb()
    if not args.replay:
        q = setup_quest_adb(adb, wait_auth_sec=args.wait_auth, launch_app=not args.no_launch_app)
        print(f"✅ Quest 已就绪: {q['model'] or 'Quest'} ({q['serial']})，10/10 端口映射完成。")

        if not (port_open(8130) and port_open(8766)):
            env = os.environ.copy()
            if adb:
                env['PATH'] = f"{Path(adb).parent}:{env.get('PATH', '')}"
            env['QUEST_CALIBRATION_DIR'] = str(STAGE2_REPO / 'calibrations')
            pid, _ = spawn_bg(
                [str(STAGE2_VENV / 'quest-tracker-hub'),
                 '--calibration', str(DEFAULT_CALIBRATION),
                 '--target-bind', 'tcp://127.0.0.1:8130',
                 '--web-host', '127.0.0.1', '--web-port', '8766'],
                'vr-hub.log', cwd=str(STAGE2_REPO), env=env,
            )
            pids['hub'] = pid
            if not wait_port(8130, 8.0):
                raise RuntimeError('quest-tracker-hub 启动超时，请查看 ~/Library/Application Support/NYUSH-RM-Sim/logs/vr-hub.log')
            print('✅ 已启动 quest-tracker-hub (8130 / 8766)')
        else:
            print('✅ 复用已运行的 quest-tracker-hub (8130 / 8766)')

        if not port_open(8767):
            pid, _ = spawn_bg(
                [str(STAGE2_VENV / 'python'), 'server.py'],
                'vr-gripper.log', cwd=str(STAGE2_GRIPPER),
            )
            pids['gripper'] = pid
            if not wait_port(8767, 6.0):
                raise RuntimeError('虚拟夹爪服务 (:8767) 启动超时')
            print('✅ 已启动虚拟夹爪映射服务 (http://127.0.0.1:8767/)')
        else:
            print('✅ 复用已运行的虚拟夹爪映射服务 (:8767)')

    # Always restart bridge cleanly for the requested target/seat/room.
    stop_bridge_processes()
    sim_url = sim_url_for(args.target, args.port)
    key = read_room_key(args.target)
    env = os.environ.copy()
    env['RM_ROOM_KEY'] = key
    bridge_cmd = [
        str(SIM_PYTHON), str(BRIDGE_SCRIPT),
        '--url', sim_url, '--room', args.room, '--seat', str(args.seat),
    ]
    if args.replay:
        bridge_cmd += ['--replay', str(args.replay)]
    else:
        gain = getattr(args, 'gain', 1.25)
        use_mapper = getattr(args, 'use_mapper', False)
        if not use_mapper and has_pyzmq():
            bridge_cmd += ['--zmq', 'tcp://127.0.0.1:8130', '--gain', str(gain)]
        else:
            bridge_cmd += ['--mapper', 'http://127.0.0.1:8767/api/state', '--mapper-clock']
            if gain is not None:
                bridge_cmd += ['--gain', str(gain)]
    pid, log_path = spawn_bg(bridge_cmd, 'vr-bridge.log', cwd=str(ROOT), env=env)
    pids['bridge'] = pid
    save_pids(pids)
    time.sleep(1.0)
    if not pid_alive(pid):
        err = log_path.read_text(encoding='utf8', errors='replace')[-600:]
        raise RuntimeError(f'vr_heavy_bridge 启动失败:\n{err}')

    seat_name = '红 03 Heavy' if args.seat == 2 else ('蓝 03 Heavy' if args.seat == 5 else f'Seat {args.seat}')
    print(f'✅ 已桥接仿真室 {sim_url} (room={args.room}, {seat_name}, seat={args.seat})')
    print('\n操作提示:')
    print('  1. 在 Quest 中确认 FrankaBot 在前台，先按右手柄 B 暂停，再按 B 恢复接管；')
    print('  2. 移动/旋转右手柄带动重装机械臂末端与手腕姿态，扳机开合夹爪；')
    print('  3. 浏览器按 C 观战该重装席位，按 V 切腕部视角，按 Shift+P 开右下角画中画，按 M 查看 7 关节状态。')
    cmd_status()


def interactive_menu():
    cmd_status()
    print('请选择操作:')
    print('  [1] 一键连接 本机 Mac  · 红 03 Heavy (seat 2)')
    print('  [2] 一键连接 本机 Mac  · 蓝 03 Heavy (seat 5)')
    print('  [3] 一键连接 联想 Ubuntu · 红 03 Heavy (seat 2)')
    print('  [4] 一键连接 联想 Ubuntu · 蓝 03 Heavy (seat 5)')
    print('  [s] 刷新状态')
    print('  [0] 停止所有 VR 服务')
    choice = input('\n输入选项并回车 [默认 1]: ').strip().lower() or '1'
    if choice == '0':
        stop_all()
        return 0
    if choice == 's':
        cmd_status()
        return 0
    mapping = {
        '1': ('mac', 2),
        '2': ('mac', 5),
        '3': ('lenovo', 2),
        '4': ('lenovo', 5),
    }
    if choice not in mapping:
        print('无效选项。')
        return 1
    target, seat = mapping[choice]
    ns = argparse.Namespace(target=target, seat=seat, room='default', port=8765,
                            wait_auth=30, no_launch_app=False, replay=None,
                            gain=1.25, use_mapper=False)
    cmd_up(ns)
    return 0


def main():
    parser = argparse.ArgumentParser(description='一键启动/管理 Quest VR 重装机械臂仿真控制链路')
    sub = parser.add_subparsers(dest='cmd')

    p_up = sub.add_parser('up', help='一键启动 Quest ADB + Hub + 虚拟夹爪 + 仿真桥接')
    p_up.add_argument('-t', '--target', choices=('mac', 'lenovo'), default='mac')
    p_up.add_argument('-s', '--seat', type=int, default=2, help='Heavy 席位 (默认 2=红03, 5=蓝03)')
    p_up.add_argument('--room', default='default')
    p_up.add_argument('--port', type=int, default=8765)
    p_up.add_argument('--gain', type=float, default=1.25, help='VR 末端平移灵敏度倍率 (默认 1.25)')
    p_up.add_argument('--use-mapper', action='store_true', help='强制走 :8767 HTTP 虚拟夹爪映射而非直连 ZMQ')
    p_up.add_argument('--wait-auth', type=int, default=30, help='等待 Quest USB 调试授权秒数')
    p_up.add_argument('--no-launch-app', action='store_true', help='不自动唤起 Quest 内的 FrankaBot')
    p_up.add_argument('--replay', type=Path, default=None, help='离线回放 jsonl 轨迹')

    sub.add_parser('status', help='查看整条 VR 链路实时状态')
    sub.add_parser('stop', help='停止所有 VR 后台服务（不影响仿真室）')
    sub.add_parser('menu', help='进入交互菜单')

    args = parser.parse_args()
    if args.cmd in (None, 'menu'):
        return interactive_menu()
    if args.cmd == 'status':
        cmd_status()
        return 0
    if args.cmd == 'stop':
        stop_all()
        return 0
    if args.cmd == 'up':
        cmd_up(args)
        return 0
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except RuntimeError as exc:
        print(f'\n❌ {exc}', file=sys.stderr)
        raise SystemExit(1)
