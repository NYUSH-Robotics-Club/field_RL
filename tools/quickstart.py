"""Private CLI identity, room transport and loopback-only automatic startup."""
import getpass
import hashlib
import hmac
import json
import os
from pathlib import Path
import re
import secrets
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlencode, urlsplit
from urllib.request import HTTPRedirectHandler, Request, build_opener

from arena.cad_package import canonical


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args):
        return None


class RoomError(ValueError):
    def __init__(self, code, detail):
        super().__init__(f'HTTP {code} {detail}')
        self.code = code


def default_identity(watching):
    # Different VS Code watchers, even under one login, must not share a lease.
    # One-shot commands in the same shell use a stable parent process identity.
    user = re.sub('[^A-Za-z0-9_.-]', '_', getpass.getuser())[:20] or 'user'
    host = re.sub('[^A-Za-z0-9_.-]', '_', socket.gethostname())[:22]
    return f'{user}@{host}-' + (f'watch{os.getpid()}' if watching else str(os.getppid()))


def token(identity, address):
    """Do not let knowing the public label confer ownership of another machine's lease."""
    directory = Path(os.getenv('RMSIM_DEBUG_DIR') or Path.home()/'.config/rm-sim')
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    path = directory / 'debugger.key'
    if not path.exists():
        with tempfile.NamedTemporaryFile(dir=directory, delete=False) as tmp:
            tmp.write(secrets.token_bytes(32))
        try:
            os.link(tmp.name, path)  # Atomic no-overwrite if two tools start together.
        except FileExistsError:
            pass
        finally:
            Path(tmp.name).unlink()
    if path.is_symlink() or (os.name == 'posix' and path.stat().st_mode & 0o077):
        raise ValueError('调试身份文件必须由当前用户私有')
    seed = path.read_bytes()
    if len(seed) != 32:
        raise ValueError('调试身份文件损坏')
    return hmac.new(seed, f'{address}\n{identity}'.encode(), hashlib.sha256).hexdigest()


class Client:
    def __init__(self, args, watching=False):
        url = urlsplit(args.url)
        if (url.scheme not in ('http', 'https') or not url.hostname or url.username is not None
                or url.path not in ('', '/') or url.port == 0):
            raise ValueError('请提供房间根地址 http(s)://host:port/')
        query = parse_qs(url.query)
        frag = parse_qs(url.fragment).get('key', [''])[0] if '=' in url.fragment else url.fragment
        self.key = args.key or frag or query.get('key', [''])[0] or os.getenv('RMSIM_KEY')
        self.room = args.room or query.get('room', ['default'])[0]
        self.base = f'{url.scheme}://{url.netloc}'
        self.url = self.base + '/' + ('?' + urlencode(dict(room=self.room)) if self.room != 'default' else '')
        self.identity = args.debugger or os.getenv('RMSIM_DEBUGGER') or default_identity(watching)
        if not re.fullmatch('[A-Za-z0-9_@.-]{1,64}', self.identity):
            raise ValueError('调试者 ID 需要 1–64 位英文、数字或 _ @ . -')
        self.child = None

    def request(self, endpoint, data=None, *, method=None, timeout=45):
        headers = {'Content-Type': 'application/json'}
        query = {'key': self.key} if self.key else {}
        if endpoint.split('/')[0] != 'rooms':
            query['room'] = self.room
            if data is not None:
                headers.update({'X-Debugger-Id': self.identity,
                                'X-Debugger-Token': token(self.identity, self.base)})
        address = self.base + '/api/' + endpoint + ('?' + urlencode(query) if query else '')
        req = Request(address, data=canonical(data) if data is not None else None, method=method, headers=headers)
        try:
            with build_opener(NoRedirect).open(req, timeout=timeout) as response:
                return json.load(response)
        except HTTPError as exc:
            try:
                detail = json.load(exc)['reason']
            except (KeyError, ValueError, TypeError):
                detail = exc.reason
            raise RoomError(exc.code, detail) from None
        except URLError as exc:
            if isinstance(exc.reason, ConnectionRefusedError):
                raise ConnectionRefusedError(f'连接失败 {exc.reason}') from None
            raise ValueError(f'连接失败 {exc.reason}') from None

    def connect(self, auto_start=False):
        """Only spawn after a refused connection. Never replace an existing service."""
        try:
            self.request('rooms')
        except ConnectionRefusedError:
            if not auto_start:
                raise
            self._spawn()
        deadline = time.monotonic() + 30
        create = self.child and self.room != 'default'
        while time.monotonic() < deadline:
            if self.child and self.child.poll() is not None:
                raise ValueError('启动本机房间失败，请核对端口、密钥和项目环境')
            try:
                if create:
                    self.request('rooms', dict(id=self.room, field='ul1', profile='sample'))
                    create = False
                return self.request('flash/status')
            except ConnectionRefusedError:
                if not self.child:
                    raise
            except RoomError as exc:
                if exc.code != 503:
                    raise
            time.sleep(.1)
        raise ValueError('等待房间启动超时')

    def _spawn(self):
        url = urlsplit(self.base)
        if url.scheme != 'http' or url.hostname not in ('127.0.0.1', 'localhost') or not url.port:
            raise ValueError('自动启动仅支持本机 http://127.0.0.1:端口')
        root = Path(__file__).resolve().parents[1]
        recordings = os.getenv('RMSIM_RECORDINGS') or str(root/'results/quickstart-recordings'/str(url.port))
        cmd = [sys.executable, str(root/'server.py'), '--port', str(url.port),
               '--field', 'ul1', '--profile', 'sample', '--recordings', recordings]
        env = os.environ.copy()
        if self.key:
            env['RMSIM_KEY'] = self.key
            cmd += ['--loopback-only', '--key-env', 'RMSIM_KEY']
        self.child = subprocess.Popen(cmd, cwd=root, env=env, start_new_session=True,
                                      stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                      stderr=subprocess.DEVNULL)

    def abort_start(self):
        if self.child and self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()


class WatchLeases:
    """Keep leases alive during slow compiles. Never reacquire a lost lease silently."""
    def __init__(self, client):
        self.client = client
        self.leases = {}
        self.error = None
        self.guard = threading.Lock()
        self.stop = threading.Event()
        self.thread = None

    def _renew(self, delay):
        while not self.stop.wait(delay):
            with self.guard:
                try:
                    for key in self.leases:
                        self.client.request('debug-lock/acquire', dict(model_key=key, renew=True), timeout=5)
                except (OSError, ValueError) as exc:
                    self.error = exc
                    return

    def _release(self, key):
        try:
            self.client.request('debug-lock/release', dict(model_key=key), timeout=5)
        except (OSError, ValueError) as exc:
            print(f'rmsim: {key} 解锁失败，等待租约过期 {exc}', file=sys.stderr)

    def flash(self, seat, data, *, watch):
        with self.guard:
            if self.error:
                raise self.error
            if 'robot' in data:
                target = dict(model_key='custom:' + data['robot']['model']['id'])
            elif self.leases:
                target = dict(model_key=next(iter(self.leases)))
            else:
                target = dict(seat=seat)
            if target.get('model_key') in self.leases:
                target['renew'] = True
            lease = self.client.request('debug-lock/acquire', target)
            key = lease['model_key']
            try:
                result = self.client.request('flash', dict(data, seat=seat, model_key=key, run_check=True))
            except BaseException:
                if lease['acquired']:
                    self._release(key)
                raise
            if watch:
                # Geometry changes create immutable model revisions. Hold the original
                # model and the current revision only, retiring older revisions.
                self.leases.setdefault(key, lease['acquired'])
                for old in list(self.leases)[1:]:
                    if old != key and self.leases.pop(old):
                        self._release(old)
                if not self.thread:
                    delay = min(30., lease['remaining_s']/3)
                    self.thread = threading.Thread(target=self._renew, args=(delay,), daemon=True)
                    self.thread.start()
            return dict(lock=lease, flash=result)

    def close(self):
        if self.thread:
            self.stop.set()
            self.thread.join()
            for key, acquired in self.leases.items():
                if acquired:
                    self._release(key)
