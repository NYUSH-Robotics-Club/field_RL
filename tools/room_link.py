#!/usr/bin/env python3
"""Quickly inspect live RM-Sim rooms (Mac local / Mac LAN / Lenovo Ubuntu)
and print, copy, or open ready-to-share `#key=...` invitation links.

Never writes keys to disk or logs; keys are read on demand from local/remote
0600 `lan.key` files.
"""
import argparse
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import urllib.error
import urllib.request

MAC_KEY_FILE = Path.home() / 'Library' / 'Application Support' / 'NYUSH-RM-Sim' / 'lan.key'
DEFAULT_PORT = 8765
DEFAULT_LENOVO_ALIAS = os.getenv('RM_SIM_LENOVO_SSH', 'lenovo-ubuntu')
DEFAULT_LENOVO_HOST = os.getenv('RM_SIM_LENOVO_HOST', '10.209.84.51')


def detect_lan_ip():
    """Return the active macOS/Linux LAN IPv4 address without external calls."""
    # Prefer macOS Wi-Fi / Ethernet interface addresses, then routing fallback.
    for iface in ('en0', 'en1', 'en2'):
        try:
            out = subprocess.check_output(
                ['ipconfig', 'getifaddr', iface], stderr=subprocess.DEVNULL, text=True, timeout=2
            ).strip()
            if out and not out.startswith('127.'):
                return out
        except Exception:
            pass
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('10.255.255.255', 1))
            ip = s.getsockname()[0]
            if ip and not ip.startswith('127.'):
                return ip
    except Exception:
        pass
    return None


def read_mac_key(path=MAC_KEY_FILE):
    try:
        text = Path(path).read_text(encoding='utf8').strip()
        return text or None
    except OSError:
        return None


def read_lenovo_key(alias=DEFAULT_LENOVO_ALIAS):
    try:
        out = subprocess.check_output(
            ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3', alias, 'cat ~/.config/rm-sim/lan.key'],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=5,
        ).strip()
        return out or None
    except Exception:
        return None


def probe_room(host, port, key=None):
    """Query `/api/status` and return a compact status dict."""
    base = f'http://{host}:{port}'
    url = f'{base}/api/status' + (f'?key={key}' if key else '')
    try:
        with urllib.request.urlopen(url, timeout=2.5) as resp:
            data = json.loads(resp.read().decode('utf8'))
        return {
            'online': bool(data.get('ok')),
            'http': 200,
            'version': data.get('version'),
            'field': data.get('field'),
            'profile': data.get('profile'),
            'cars': data.get('cars'),
            'clients': data.get('clients', 0),
            'mode': data.get('mode'),
        }
    except urllib.error.HTTPError as exc:
        return {'online': False, 'http': exc.code, 'error': f'HTTP {exc.code}'}
    except Exception as exc:
        return {'online': False, 'http': None, 'error': str(exc)}


def mac_firewall_enabled():
    fw = '/usr/libexec/ApplicationFirewall/socketfilterfw'
    if not os.path.exists(fw):
        return None
    try:
        out = subprocess.check_output([fw, '--getglobalstate'], stderr=subprocess.DEVNULL, text=True, timeout=2)
        return 'enabled' in out.lower()
    except Exception:
        return None


def mask_url(url):
    if '#key=' not in url:
        return url
    prefix, secret = url.split('#key=', 1)
    shown = secret[:4] + '…' + secret[-4:] if len(secret) > 10 else '***'
    return f'{prefix}#key={shown}'


def copy_clipboard(text):
    for cmd in (['pbcopy'], ['xclip', '-selection', 'clipboard'], ['xsel', '--clipboard', '--input']):
        if shutil.which(cmd[0]):
            subprocess.run(cmd, input=text, text=True, check=True)
            return True
    return False


def open_browser(url):
    for cmd in (['open', url], ['xdg-open', url]):
        if shutil.which(cmd[0]):
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
    return False


def collect_entries(port=DEFAULT_PORT, lenovo_host=DEFAULT_LENOVO_HOST,
                    lenovo_alias=DEFAULT_LENOVO_ALIAS, include_lenovo=True):
    mac_key = read_mac_key()
    lan_ip = detect_lan_ip()
    mac_status = probe_room('127.0.0.1', port, mac_key)
    entries = []

    def build_url(host, key):
        return f'http://{host}:{port}/#key={key}' if key else f'http://{host}:{port}/'

    entries.append({
        'id': 'mac',
        'label': '本机 Mac（仅自己打开）',
        'host': '127.0.0.1',
        'url': build_url('127.0.0.1', mac_key),
        'has_key': bool(mac_key),
        'status': mac_status,
    })

    if lan_ip:
        lan_status = probe_room(lan_ip, port, mac_key)
        entries.append({
            'id': 'lan',
            'label': f'本机 Mac 局域网（发给同网队友 · {lan_ip}）',
            'host': lan_ip,
            'url': build_url(lan_ip, mac_key),
            'has_key': bool(mac_key),
            'status': lan_status,
        })

    if include_lenovo:
        lenovo_key = read_lenovo_key(lenovo_alias)
        lenovo_status = probe_room(lenovo_host, port, lenovo_key)
        entries.append({
            'id': 'lenovo',
            'label': f'联想 Ubuntu 服务器（推荐多人联机 · {lenovo_host}）',
            'host': lenovo_host,
            'url': build_url(lenovo_host, lenovo_key),
            'has_key': bool(lenovo_key),
            'status': lenovo_status,
        })
    return entries


def format_status(st):
    if st.get('online'):
        return (f"在线  v{st.get('version') or '?'}  {st.get('field')}/{st.get('profile')}  "
                f"{st.get('cars')}车  当前 {st.get('clients', 0)} 人在线")
    return f"离线/不可达 ({st.get('error') or 'unknown'})"


def print_table(entries, mask=False):
    print('\n=== NYUSH RM-Sim 房间链接一览 ===')
    for idx, e in enumerate(entries, 1):
        shown_url = mask_url(e['url']) if mask else e['url']
        icon = '✅' if e['status'].get('online') else '⚠️'
        print(f"\n[{idx}] {e['label']}")
        print(f"    状态: {icon} {format_status(e['status'])}")
        print(f"    链接: {shown_url}")
    if mac_firewall_enabled():
        print('\n提示: 当前 macOS 防火墙已开启；若队友无法打开 [2] Mac 局域网链接，请在')
        print('      「系统设置 → 网络 → 防火墙 → 选项」放行 Python，或直接改用 [3] 联想服务器。')


def main():
    parser = argparse.ArgumentParser(description='一键查看、复制或打开 NYUSH RM-Sim 房间邀请链接')
    parser.add_argument('-t', '--target', choices=('mac', 'lan', 'lenovo'),
                        help='直接选择目标房间（不进入交互菜单）')
    parser.add_argument('-c', '--copy', action='store_true', help='将选中链接复制到剪贴板')
    parser.add_argument('-o', '--open', action='store_true', help='在默认浏览器中打开选中链接')
    parser.add_argument('--no-lenovo', action='store_true', help='跳过联想服务器探测')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    parser.add_argument('--mask', action='store_true', help='脱敏隐藏密钥明文（用于截图/排查）')
    parser.add_argument('--json', action='store_true', help='以 JSON 格式输出（自动配合 --mask 可脱敏）')
    parser.add_argument('-i', '--interactive', action='store_true', help='进入交互菜单一键复制或打开')
    args = parser.parse_args()

    entries = collect_entries(port=args.port, include_lenovo=not args.no_lenovo)
    by_id = {e['id']: e for e in entries}

    if args.json:
        out = [
            {**e, 'url': mask_url(e['url']) if args.mask else e['url']}
            for e in entries
        ]
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0

    if args.target:
        entry = by_id.get(args.target)
        if not entry:
            print(f'未找到目标: {args.target}', file=sys.stderr)
            return 1
        url = entry['url']
        print(mask_url(url) if args.mask else url)
        if args.copy and not args.mask:
            if copy_clipboard(url):
                print('已复制到剪贴板。', file=sys.stderr)
        if args.open and not args.mask:
            open_browser(url)
        return 0

    print_table(entries, mask=args.mask)
    if args.interactive and not args.mask and sys.stdin.isatty():
        print('\n输入编号复制链接（如 2 或 3），加 o 同时打开浏览器（如 3o），回车退出：', end=' ', flush=True)
        choice = sys.stdin.readline().strip().lower()
        if not choice:
            return 0
        want_open = choice.endswith('o')
        num_str = choice[:-1] if want_open else choice
        if num_str.isdigit() and 1 <= int(num_str) <= len(entries):
            picked = entries[int(num_str) - 1]
            copied = copy_clipboard(picked['url'])
            print(f"\n已选择: {picked['label']}")
            if copied:
                print('已复制到剪贴板，可直接粘贴发给队友！')
            if want_open:
                open_browser(picked['url'])
                print('已在浏览器中打开。')
        else:
            print('无效输入，已退出。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
