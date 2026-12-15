"""Private session key handling for the Ubuntu user service. Never print probe URLs."""
import http.client
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import shlex
import subprocess
import sys
import tempfile
import time

RUNTIME = Path(os.environ.get('XDG_RUNTIME_DIR') or f'/run/user/{os.getuid()}')
SESSION = RUNTIME / 'rm-sim-session'
KEY = Path.home() / '.config/rm-sim/lan.key'
LOCAL = 'http://127.0.0.1:8765/'


def private_key(path):
    if path.is_symlink() or not path.is_file():
        raise SystemExit('Expected a regular room key file')
    info = path.stat()
    if info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise SystemExit('Room key must be private to the service owner')
    key = path.read_text(encoding='ascii').strip()
    if not re.fullmatch('[A-Za-z0-9_-]{27,128}', key):
        raise SystemExit('Invalid room key file')
    return key


def session_key():
    if not SESSION.exists():
        return ''
    for line in SESSION.read_text().splitlines():
        if line.startswith('RM_SESSION_OPTIONS='):
            options = shlex.split(line.partition('=')[2])
            for i, flag in enumerate(options):
                if flag == '--lan-key-file' or flag.startswith('--lan-key-file='):
                    filename = flag.partition('=')[2] or next(iter(options[i+1:]), '')
                    return private_key(Path(filename))
    return ''


def status(key):
    conn = http.client.HTTPConnection('127.0.0.1', 8765, timeout=2)
    try:
        conn.request('GET', '/api/status' + ('?key=' + key if key else ''))
        response = conn.getresponse()
        if response.status == 200:
            data = json.load(response)
            if data.get('ok'):
                return data
    except (OSError, ValueError, http.client.HTTPException):
        pass
    finally:
        conn.close()


def ready(key):
    for _ in range(80):
        if status(key):
            return
        time.sleep(.25)
    raise SystemExit('Room not ready. Check the session configuration and service log.')


def open_browser(key):
    if not key:
        subprocess.run(['xdg-open', LOCAL], check=True)
        return
    # Avoid putting the key in xdg-open/browser arguments or desktop logs.
    with tempfile.TemporaryDirectory(dir=RUNTIME) as folder:
        page = Path(folder) / 'open.html'
        page.write_text(f'<meta charset="utf-8"><script>location.replace("{LOCAL}#key={key}")</script>')
        subprocess.run(['xdg-open', page.as_uri()], check=True)
        time.sleep(15)  # Desktop openers return before the browser reads the file.


def lan_address(args):
    if not args:
        addresses = subprocess.check_output(['hostname', '-I'], text=True).split()
        args = [ip for ip in map(ipaddress.ip_address, addresses)
                if ip.version == 4 and ip.is_private and not ip.is_loopback]
    if len(args) != 1:
        raise SystemExit('Specify the host LAN IPv4 address: deploy/lan-key.sh LAN_IP')
    ip = ipaddress.IPv4Address(args[0])
    if not ip.is_private or ip.is_loopback or ip.is_unspecified:
        raise SystemExit('Expected a private LAN IPv4 address')
    return ip


def enable(args):
    address = lan_address(args)
    if not re.fullmatch(r'[/a-zA-Z0-9_.-]+', str(KEY)):
        raise SystemExit('Unsupported key path for systemd session options')
    KEY.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    if not KEY.exists():
        with os.fdopen(os.open(KEY, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as stream:
            stream.write(secrets.token_urlsafe(32) + '\n')
    key = private_key(KEY)
    contents = f'RM_SESSION_OPTIONS=--lan-key-file {KEY}\n'
    changed = not SESSION.exists() or SESSION.read_text() != contents
    if changed:
        with tempfile.NamedTemporaryFile('w', dir=RUNTIME, delete=False) as stream:
            stream.write(contents)
        os.replace(stream.name, SESSION)
    subprocess.run(['systemctl', '--user', 'restart' if changed else 'start', 'rm-sim.service'], check=True)
    ready(key)
    if status(''):
        raise SystemExit('Room accepts unkeyed requests. Check the service session options.')
    print(f'http://{address}:8765/#key={key}')


if __name__ == '__main__':
    os.umask(0o077)
    action = sys.argv[1]
    if action == 'enable':
        enable(sys.argv[2:])
    elif action == 'probe':
        data = status(session_key())
        if not data:
            sys.exit(1)
        print(json.dumps(data))
    elif action == 'open':
        key = session_key()
        ready(key)
        open_browser(key)
