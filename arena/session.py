"""One authoritative timeline. Commands arrive from the network via a bounded queue."""
from bisect import bisect_right
from collections.abc import Callable
from hashlib import sha256
import json
import logging
import math
import os
import queue
from pathlib import Path
import sys
import threading
import time
from .world import CAD, World, PERIOD, FIELDS, STOP, lineup
from .flash import Flash, Revision
from .debug_lock import Conflict, Debugger, DebugLocks, model_key
from .league import AMMO_LOT, duration
from .rmul import infantry
from .rune import rune_display
from .cart import parse_vehicle
from .armor_vision import ArmorVisionSystem
from .sentry_engage import VisionEngagementPolicy
from .nav_adapter import available as has_navigation
from .nav_packet import SEAT as NAV_SEAT
from .nav_session import NavigationSlot

LOG = logging.getLogger('room')
VERSION = "1.3.0"
CONTROL_ZONE_VERSIONS = (VERSION, "1.2.0", "1.1.0", "0.5.0", "0.4.0")
FRAME_PERIOD = 1 / 60
AssistHook = Callable[[World, int, ArmorVisionSystem, tuple, float], tuple]


def scalar(value, low=-1, high=1):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('输入数值无效')
    return max(low, min(high, float(value)))


class Room:
    def __init__(self, first, folder, factory=World, profile='sample', *, engagement_policy=None,
                 assist_hook: AssistHook | None = None,
                 seat_profiles: list[str] | tuple[str, ...] | None = None):
        self.factory = factory
        self.folder = Path(folder)
        self.folder.mkdir(exist_ok=True, parents=True)
        self.world = None
        self.initial_field = first
        self.pending = first
        self.profile = self.pending_profile = 'mixed' if seat_profiles is not None else profile
        self.pending_seats = seat_profiles
        self.pending_relief = False
        self.vehicle_edits = {}
        self.vehicle_rev = {}
        self.flash = Flash()
        self.room_id = 'default'
        self.debug_locks = DebugLocks()
        self.arm_lease = None
        self.arm_sources = {}
        self.debuggers = {}
        self.local_debugger = Debugger('offline', 'local')
        self.serial = 0
        self.loading = first
        self.members = {}
        self.default_policy = engagement_policy is None
        self.navigation = NavigationSlot(engagement_policy)
        # Offline stepping retains full sensor histories for deterministic analysis.
        self.realtime = False
        self._profile_ticks = os.getenv('RM_SIM_PERF') == '1'
        self._peak_tick = self._peak_vision = self._next_report = 0.
        self.input_seq = {}
        self.controls = {}
        self.step_deltas = {}
        self.vision_seats = set()
        if assist_hook is None:
            from .sentry_engage import universal_armor_assist
            assist_hook = universal_armor_assist
        self.assist_hook = assist_hook
        self.armor_assist_seats = set()
        self.armor_subscribers = {}  # seat -> set of connections, including spectators
        self.armor_visions = {}      # seat -> camera, or None after a failed start
        self.next_performance = {}
        self.paused = False
        self.recording = False
        self.frames = []
        self.free = False
        self.archive = None
        self.cursor = None
        self.original_pause = False
        self.timestamps = []
        self.hz = 0
        self.seq = 0
        self.round_id = 0
        self.queue = queue.Queue(4096)
        self.errors = queue.SimpleQueue()
        self.notices = queue.SimpleQueue()
        self.stop = threading.Event()
        self.packet = b''
        self.fault = None
        self.publish()

    def file(self):
        extra = '-relief' if self.world.relief else ''
        if self.free:
            extra += '-free-ball' if self.world.ball else '-free'
        if self.profile == 'mixed':
            extra += '-' + '-'.join(self.world.seat_profiles)
        if self.world.vehicles:
            key = json.dumps(self.world.vehicles,sort_keys=True,ensure_ascii=True)
            extra += '-' + sha256(key.encode()).hexdigest()[:16]
        stem = self.world.field + '-' + self.profile + extra
        if 'custom:' in stem:  # Windows forbids colon and long per-seat filenames.
            stem = self.world.field + '-custom-' + sha256(stem.encode()).hexdigest()[:24]
        return self.folder / (stem + '-latest.json')

    def close_vision(self):
        """Release GL contexts on the same thread that rendered them."""
        self.armor_subscribers.clear()
        self.armor_assist_seats.clear()
        self._trim_armor(close_policy=True)

    def _trim_armor(self, *, close_policy=False):
        policy = self.navigation.engagement_policy
        for seat in self.armor_visions.keys() - self.armor_subscribers.keys() - self.armor_assist_seats:
            camera = self.armor_visions.pop(seat)
            if camera is not None and camera is not getattr(policy, '_vision', None):
                camera.close()
        # A first seat assignment must not discard the unused warm context.
        warm = (self.realtime and self.default_policy and policy is not None
                and policy._vision is not None and not policy._vision.frame_count)
        if (isinstance(policy, VisionEngagementPolicy) and NAV_SEAT not in self.armor_visions
                and (close_policy or not warm and getattr(self.navigation.driver, 'policy', None) is not policy)):
            policy.close()

    def _leave_armor(self, uid, seat):
        self.armor_assist_seats.discard(seat)
        for i, viewers in list(self.armor_subscribers.items()):
            viewers.discard(uid)
            if not viewers:
                del self.armor_subscribers[i]
        self._trim_armor()

    def _armor_command(self, uid, msg):
        driven = self.members[uid]
        seat = msg.get('seat', driven)
        enabled = msg.get('enabled')
        if type(seat) is not int or not 0 <= seat < len(self.world.carts):
            raise ValueError('无效驾驶席')
        if type(enabled) is not bool:
            raise ValueError('请指定视觉开关')
        if enabled and (self.cursor is not None or self.pending or self.loading):
            raise ValueError('请在现场启用视觉')
        if msg['type'] == 'armorAssist':
            if (seat != driven or self.world.seat_profiles[seat] not in ('sentry', 'cross')
                    or self.world.carts[seat].gimbal is None):
                raise ValueError('视觉辅瞄仅限本人驾驶的云台车辆')
            if enabled:
                self.armor_assist_seats.add(seat)
            else:
                self.armor_assist_seats.discard(seat)
        elif enabled:
            self.armor_subscribers.setdefault(seat, set()).add(uid)
        elif seat in self.armor_subscribers:
            self.armor_subscribers[seat].discard(uid)
            if not self.armor_subscribers[seat]:
                del self.armor_subscribers[seat]
        self._trim_armor()

    def _armor_camera(self, seat):
        if seat not in self.armor_visions:
            policy = getattr(self.navigation.driver, 'policy', self.navigation.engagement_policy)
            # Use the policy's lazy factory in either activation order. A later
            # autonomous lease will inherit the existing Operator View camera.
            if (seat == NAV_SEAT and self.world.profile == 'sentry' and self.world.field == 'ul3'
                    and isinstance(policy, VisionEngagementPolicy)):
                camera = policy._vision or policy._ensure_vision(self.world, seat)
            else:
                camera = self.world.carts[seat].armor_vision(self.world.teams[seat])
            self.armor_visions[seat] = camera
        return self.armor_visions[seat]

    def _update_armor(self, seats, now_s, *, frozen_wall_s=None):
        owner = getattr(self.navigation.driver, 'policy', None)
        for seat in seats:
            try:
                camera = self._armor_camera(seat)
                # A viewer must not restart capture during a navigation pause.
                # Explicit assist and paused-room latency delivery still run.
                if (seat == NAV_SEAT and frozen_wall_s is None and seat not in self.armor_assist_seats
                        and isinstance(owner, VisionEngagementPolicy) and camera is owner._vision):
                    continue
                # The driver may have run the same camera on this physics tick.
                if camera is not None and (frozen_wall_s is not None or camera.last_update_s != now_s):
                    camera.update(self.world.data, now_s, frozen_wall_s=frozen_wall_s)
            except Exception:
                LOG.exception('Operator camera unavailable for seat %d', seat)
                camera = self.armor_visions.get(seat)
                if camera is not None:
                    if camera is getattr(self.navigation.engagement_policy, '_vision', None):
                        self.navigation.engagement_policy.close()
                    else:
                        camera.close()
                self.armor_visions[seat] = None

    def bind_navigation(self):
        # The default policy also caches time-dependent state across ticks.
        if self.default_policy:
            self.navigation.engagement_policy = VisionEngagementPolicy()
        self.navigation.bind(self.world)
        if (self.realtime and self.default_policy and self.world.profile == 'sentry'
                and has_navigation(self.world)
                and (sys.platform == 'darwin' or os.environ.get('MUJOCO_GL') == 'egl')):
            # Context creation belongs to field loading, outside the tick clock.
            self._prepare_camera()

    def _prepare_camera(self):
        policy = self.navigation.engagement_policy
        if policy._vision is not None:
            policy._vision.defer_render = True
            return
        start = time.monotonic()
        camera = policy._ensure_vision(self.world, NAV_SEAT)
        if camera is None:
            LOG.warning('Sentry RGB camera initialization failed')
            return
        camera.defer_render = True
        elapsed = (time.monotonic() - start)*1000
        try:
            from OpenGL import GL
            vendor = GL.glGetString(GL.GL_VENDOR).decode(errors='replace')
            renderer = GL.glGetString(GL.GL_RENDERER).decode(errors='replace')
            LOG.info('Sentry RGB %dx%d %g fps GL_VENDOR=%s GL_RENDERER=%s init=%.1f ms',
                     camera.width, camera.height, camera.fps, vendor, renderer, elapsed)
        except Exception as exc:
            LOG.warning('Could not read OpenGL driver strings (%s)', type(exc).__name__)

    def load(self):
        self.navigation.cancel()
        self.close_vision()
        requested = self.pending
        self.pending = None
        self.loading = requested
        self.publish()
        try:
            options = dict(profile=self.pending_profile)
            if self.pending_seats is not None:
                options['seat_profiles'] = self.pending_seats
            if self.pending_relief and requested == 'ul3':
                options['relief'] = True
            if self.free:
                options['free'] = True
            world = self.factory(requested, **options)
        except Exception:
            self.fault = "场地加载失败，请检查服务器日志"
            LOG.exception("Could not load %s", requested)
            self.errors.put((None, self.fault))
        else:
            self.finish_record()
            self.fault = None
            self.clear_inputs()
            self.vision_seats.clear()
            self.members = dict.fromkeys(self.members, -1)
            self.world = world
            self.next_performance.clear()
            self.bind_navigation()
            self.vehicle_rev.clear()
            self.profile = self.pending_profile
            self.flash.bind(world)
            self.flash.refresh(self)
            self.round_id += 1
            self.cursor = None
            self.paused = False
            self.restore_archive()
            LOG.info("Loaded %s, %d vehicles", requested, len(world.carts))
        self.loading = None
        self.publish()

    def restore_archive(self):
        self.archive = None
        if self.file().is_file():
            try:
                rec = json.loads(self.file().read_bytes())
                if (rec['field'] == self.world.field and rec.get('profile') == self.profile
                        and (self.profile != 'mixed' or rec.get('seatProfiles') == list(self.world.seat_profiles))
                        and rec.get('vehicles',{}) == self.world.vehicles
                        and rec.get('relief',False) == self.world.relief
                        and rec.get('free',False) == self.free
                        and rec.get('practiceBall',False) == bool(self.world.ball)
                        and rec['frames'] and rec.get('version') in (*CONTROL_ZONE_VERSIONS, '0.3.0', '0.2.0')):
                    self.archive = rec
            except (OSError,KeyError,ValueError,TypeError):
                LOG.warning("Ignoring invalid local replay")

    def start_record(self):
        if self.cursor is not None:
            raise ValueError("请先退出回放")
        if not self.recording:
            self.frames = [self.world.frame()]
            self.recording = True

    def finish_record(self):
        if not self.recording:
            return
        self.recording = False
        # Never append a failed solve to an otherwise usable recording.
        if not self.fault and self.frames[-1]['t'] != round(self.world.tick * PERIOD, 3):
            try:
                self.frames.append(self.world.frame())
            except Exception:
                LOG.exception("Omitting damaged final frame")
                self.errors.put((None, '本局最后一帧异常，已跳过'))
        if len(self.frames) > 1:
            archive = dict(field=self.world.field, profile=self.profile, version=VERSION, frames=self.frames,
                           seatProfiles=list(self.world.seat_profiles), vehicles=self.world.vehicles.copy(),
                           flash=self.flash.snapshot[1], relief=self.world.relief,
                           free=self.free, duration=self.world.duration, practiceBall=bool(self.world.ball))
            try:
                tmp = self.file().with_suffix('.tmp')
                encoded = json.dumps(archive, separators=(',',':'), allow_nan=False)
                self.archive = archive
                tmp.write_text(encoded, encoding='utf-8')
                tmp.replace(self.file())
            except (ValueError, TypeError):
                LOG.exception("Invalid recording, retaining previous replay")
                self.errors.put((None, '录像数据异常，已保留上一份录像'))
            except OSError:
                LOG.exception("Could not save replay")
                self.errors.put((None, '录像暂时只保存在内存中'))
        self.frames = []

    def replay(self, enable):
        if enable:
            self.finish_record()
            if not self.archive:
                raise ValueError("当前场地没有录像")
            if self.cursor is None:
                self.original_pause = self.paused
            frames = self.archive['frames']
            self.timestamps = [f["t"]-frames[0]["t"] for f in frames]
            self.cursor = 0.
            self.paused = False
        elif self.cursor is not None:
            self.cursor = None
            self.paused = self.original_pause
        self.navigation.cancel()
        self.clear_inputs()
        self.vision_seats.clear()
        self.close_vision()

    def rebuild_world(self, free, ball):
        options = dict(seat_profiles=self.world.seat_profiles) if self.profile == 'mixed' else {}
        candidate = self.factory(self.world.field, profile=self.profile, free=free, **options,
                                 relief=self.world.relief, ball=ball)
        for seat, definition in self.world.vehicles.items():
            candidate.apply_tuning(int(seat), definition)
        if candidate.vehicles:
            candidate.reset()
        if free:
            candidate.target_mode = self.world.target_mode
            if candidate.referee:
                candidate.set_heat_mode(self.world.referee.heat_mode)
        return candidate

    def build_lineup(self, lineup, changed, override, package):
        """A new topology starts a round. Leave the old world intact until validated."""
        world = self.world
        staged = {p: world.packages[p] for p in lineup if p in world.packages}
        if package:
            staged[lineup[changed]] = (package[0], package[2])
        # Restore the original preset (including its referee roster) when
        # the last per-seat substitution has been undone.
        preset = self.flash.original_preset
        options = (dict(profile=preset) if all(p == preset for p in lineup)
                   else dict(profile='mixed', seat_profiles=lineup))
        candidate = self.factory(world.field, staged=staged, relief=world.relief,
                                 free=self.free, ball=bool(world.ball), **options)
        tuned = False
        for seat, entry in self.flash.current.items():
            cfg = override if seat == changed else entry.override
            if cfg is not None:
                candidate.apply_tuning(seat, cfg)
                tuned = True
        if tuned:
            candidate.reset()
        if self.free:
            candidate.target_mode = world.target_mode
            if candidate.referee and world.referee:
                candidate.set_heat_mode(world.referee.heat_mode)
        if any(w.number for w in candidate.data.warning):
            raise ValueError('导入后物理求解不稳定')
        return candidate

    def replace_lineup(self, candidate):
        self.navigation.cancel()
        self.close_vision()
        self.clear_inputs()
        self.vision_seats.clear()
        self.next_performance.clear()
        self.world = candidate
        self.profile = self.pending_profile = 'mixed' if candidate.mixed else candidate.profile
        self.pending_seats = candidate.seat_profiles if candidate.mixed else None
        self.fault = None
        self.bind_navigation()
        self.round_id += 1

    def release_arm(self, uid):
        for seat, source in list(self.arm_sources.items()):
            if uid != source and self.members.get(uid) != seat:
                continue
            del self.arm_sources[seat]
            if self.world and seat < len(self.world.carts):
                vr = getattr(self.world.carts[seat], 'vr', None)
                if vr:
                    vr.exit()
            if source != uid:
                self.release_arm(source)
        if uid == self.arm_lease:
            # Leave a pre-existing flash lease alone. A timed-out VR lease
            # may already belong to another room by the time a seat changes.
            self.arm_lease = None
            actor = self.debuggers.get(uid)
            if actor and not actor.closed.is_set():
                try:
                    self.debug_locks.release('profile:heavy', actor)
                except Conflict:
                    pass

    def leave_heavy(self, uid, seat):
        self.release_arm(uid)
        if self.world and 0 <= seat < len(self.world.carts):
            car = self.world.carts[seat]
            if getattr(car, 'control_mode', None) == 'vr_arm' and not car.carrying:
                car.set_control_mode('kb_mouse')

    def clear_inputs(self, uid=None):
        if uid is None:
            for driver in self.members:
                self.release_arm(driver)
        for values in (self.controls, self.step_deltas, self.input_seq):
            if uid is None:
                values.clear()
            else:
                values.pop(uid, None)

    def command(self, uid, msg, when):
        op = msg.get("type")
        if op == '_vr_http':
            result = msg['result']
            if result.set_running_or_notify_cancel():
                try:
                    if uid not in self.members or not self.world:
                        raise ValueError('驾驶席已断开')
                    self.command(uid, msg['request'], when)
                    result.set_result(dict(ok=True))
                except Exception as exc:
                    result.set_exception(exc)
            return
        if op == '_flash':
            # Only the HTTP adapter can enqueue this private command. A
            # cancelled, unstarted request must never apply after a timeout.
            result = msg['result']
            if result.set_running_or_notify_cancel():
                try:
                    result.set_result(self.flash.apply(self, msg['request']))
                except Exception as exc:
                    result.set_exception(exc)
            return
        if op == "_join":
            self.debuggers[uid] = msg.get('_actor') or Debugger(uid, uid)
            self.members[uid] = -1
            return
        if op == "_quit":
            actor = self.debuggers.pop(uid, None)
            if actor:
                self.debug_locks.disconnect(actor)
            old_seat = self.members.get(uid, -1)
            self.leave_heavy(uid, old_seat)
            if old_seat >= 0:
                self.vision_seats.discard(old_seat)
            self.navigation.cancel(uid)
            self._leave_armor(uid, old_seat)
            self.next_performance.pop(uid, None)
            self.members.pop(uid, None)
            self.vehicle_edits.pop(uid, None)
            self.clear_inputs(uid)
            if not self.members:
                self.finish_record()
                self.replay(False)
            return
        if uid not in self.members:
            return
        if not self.world:
            if op == 'reset' and self.fault:
                self.pending = self.initial_field
            return
        own = self.members[uid]
        if own >= 0 and getattr(self.world.carts[own], 'drive_locked', False):
            if op == 'input':
                self.clear_inputs(uid)
                return
            if op in ('buyAmmo', 'exchange', 'armorAssist', 'vision', 'navigation'):
                raise ValueError('机械臂操作中，底盘、云台和发射已锁定')
        if op == 'navigation':
            self.navigation.command(self, uid, msg, when)
            if (self.realtime and self.default_policy
                    and getattr(self.navigation.driver, 'policy', None) is self.navigation.engagement_policy):
                self._prepare_camera()
            return
        if op in ('armorVision', 'armorAssist'):
            return self._armor_command(uid, msg)
        if op in ('heavy_head', 'vr_arm', 'heavy_control_mode'):
            seat = own
            # An authenticated companion may only stream to the current
            # driver who has explicitly enabled VR. It cannot switch modes.
            if op == 'vr_arm' and own == -1:
                seat = msg.get('seat')
                driver = msg.get('driver')
                if (type(seat) is not int or not isinstance(driver, str)
                        or self.members.get(driver) != seat or seat < 0):
                    raise ValueError('请先选择重装驾驶席并开启 VR 控臂模式')
            if (seat < 0 or self.cursor is not None or self.pending or self.paused
                    or self.world.ended or not self.world.alive(seat)
                    or not hasattr(self.world.carts[seat], 'heavy_head')):
                raise ValueError('请在驾驶重装时操作机械臂')
            car = self.world.carts[seat]
            if op == 'heavy_control_mode':
                previous = car.control_mode
                car.set_control_mode(msg.get('mode'))
                if previous != car.control_mode:
                    self.release_arm(uid)
                    self.clear_inputs(uid)
                    self.vision_seats.discard(seat)
                return
            if op == 'vr_arm':
                if car.control_mode != 'vr_arm' or car.arm_homing:
                    raise ValueError('请先切换到 VR 控臂模式')
                if self.arm_sources.get(seat, uid) != uid:
                    raise ValueError('机械臂已有输入源')
                if self.loading or self.fault or car.disabled:
                    raise ValueError('请等待重装驾驶席就绪')
                # Compare both source clocks at ingress. The watchdog charges
                # queue time once, against the original monotonic receipt.
                queued = time.monotonic()-when if self.realtime else 0.
                if queued > .15:
                    raise ValueError('输入已过期')
                actor = self.debuggers[uid]
                lease = self.debug_locks.acquire('profile:heavy', actor, self.room_id)
                if lease['acquired']:
                    self.arm_lease = uid
                self.arm_sources[seat] = uid
                car.vr.accept(car, msg, when, time.time()-queued)
                if msg.get('enabled') is False:
                    self.release_arm(uid)
            elif car.control_mode == 'vr_arm':
                raise ValueError('请在键鼠控车模式下使用 H 自动装拆')
            elif car.heavy_head(msg.get('action', 'toggle')):
                self.release_arm(uid)
            elif car.hint:
                raise ValueError(car.hint)
            return
        if op == 'vision':
            seat = self.members[uid]
            if seat < 0:
                raise ValueError('请先选择驾驶席')
            if self.cursor is not None:
                raise ValueError('请先退出回放')
            if not self.world.supports_rune_vision(seat):
                raise ValueError('能量机关视觉仅限 RMUC 场地的云台车辆')
            want = msg.get('enabled', seat not in self.vision_seats)
            if type(want) is not bool:
                raise ValueError('请指定视觉开关')
            if want:
                self.vision_seats.add(seat)
            else:
                self.vision_seats.discard(seat)
            return
        if op == 'seat':
            i = msg.get('i')
            if type(i) is not int or i < -1 or i >= len(self.world.carts):
                raise ValueError('无效驾驶席')
            if i >= 0 and i in self.members.values() and i != self.members[uid]:
                raise ValueError('该驾驶席已有人')
            if self.members[uid] >= 0 and self.members[uid] != i:
                self.leave_heavy(uid, self.members[uid])
                self.vision_seats.discard(self.members[uid])
            if self.members[uid] != i:
                self.next_performance.pop(uid, None)
                self._leave_armor(uid, self.members[uid])
            self.members[uid] = i
            self.navigation.check(self, when)
            self.clear_inputs(uid)
            return
        if op in ('buyRevive', 'buyAmmo'):
            w, own = self.world, self.members[uid]
            seat = msg.get('seat', own)
            if (not w.match or w.match.duel or own < 0 or type(seat) is not int
                    or not 0 <= seat < len(w.carts) or w.teams[seat] != w.teams[own]
                    or (seat != own and (op != 'buyRevive' or uid != next(iter(self.members))))):
                raise ValueError('仅限 UL3 正赛本席购买，房主可为己方买活')
            if (self.cursor is not None or self.pending or self.loading or self.fault
                    or self.paused or w.ended):
                raise ValueError('请在比赛运行时购买')
            if op == 'buyRevive':
                w.referee.buy_revive(seat, w.teams[own], w.match.now)
            else:
                w.referee.buy_ammo(seat, w.teams[own], msg.get('amount', AMMO_LOT), w.match.now)
            return
        if op in ('exchange', 'performance'):
            seat = self.members[uid]
            match = self.world.match
            if (not match or match.duel or seat < 0 or self.cursor is not None
                    or self.pending is not None or type(msg.get('seat')) is not int or msg['seat'] != seat):
                raise ValueError('仅限当前 UL3 正赛驾驶席')
            if op == 'exchange':
                if self.world.ended or self.paused:
                    raise ValueError('请在比赛运行时兑换')
                match.exchange(seat, msg.get('lots'))
            else:
                if match.seats[seat].stats.role != 'infantry':
                    raise ValueError('请先选择步兵席位')
                choice = msg.get('chassis'), msg.get('launcher')
                infantry(*choice)  # Validate now, commit at the next round boundary.
                self.next_performance[uid] = choice
            return
        if op == 'vehicle':
            i = self.members[uid]
            if i < 0 or type(msg.get('seat')) is not int or i != msg['seat']:
                raise ValueError('只能更换自己当前驾驶的底盘')
            if self.cursor is not None or self.recording or self.pending is not None:
                raise ValueError('请先结束录制、退出回放或等待切换完成')
            if 'definition' not in msg:
                raise ValueError('请提供运动定义')
            raw = msg['definition']
            cfg = None if raw is None else parse_vehicle(raw)
            if when - self.vehicle_edits.get(uid, -10.) < .6:
                raise ValueError('请稍后再切换底盘')
            key = model_key(self.world.seat_profiles[i])
            with self.debug_locks.editing(key, self.debuggers[uid], self.room_id):
                self.vehicle_edits[uid] = when
                self.clear_inputs(uid)
                self.world.set_vehicle(i, cfg)
                if self.world.seat_profiles[i] != 'sentry':
                    self.navigation.cancel(uid)
                self.serial += 1
                self.vehicle_rev[i] = self.serial
                self.flash.current[i] = Revision(self.world.seat_profiles[i], cfg.as_dict() if cfg else None)
                self.flash.revisions.pop(i, None)
                self.flash.history[i].clear()
                self.flash.refresh(self)
                self.restore_archive()
            return
        if op == 'input':
            if self.members[uid] >= 0 and self.cursor is None and not self.paused:
                seq = msg.get('inSeq')
                if seq is not None and (type(seq) is not int or not 0 <= seq < 2**53):
                    raise ValueError('输入序号无效')
                profile = self.world.seat_profiles[self.members[uid]]
                velocity = profile in CAD and (msg.get('velocity') is True or msg.get('velocity_mode') is True)
                legacy = profile == 'heavy' and profile in CAD and msg.get('velocity_cmd') is True and not velocity
                bounds = (5., 5., 12.) if velocity or legacy else (1., 1., 1.)
                axes = tuple(scalar(msg.get(k, 0), -cap, cap) for k, cap in zip('flr', bounds))
                if legacy:
                    self.controls[uid] = (when, (*axes, True, msg.get('brake') is True, False, False, True),
                                          'chassis', seq, False)
                    return
                posture = msg.get('posture')
                if posture not in (None, 'extend', 'retract'):
                    raise ValueError('姿态指令无效')
                frame = msg.get('frame', 'chassis')
                if frame not in ('chassis', 'turret'):
                    raise ValueError('运动参考系无效')
                ys = scalar(msg.get('yaw_step', 0), -0.5, 0.5)
                ps = scalar(msg.get('pitch_step', 0), -0.5, 0.5)
                # yaw 正值为云台逆时针，pitch 正值为炮口上抬，posture 为 Z/X 姿态键。
                self.controls[uid] = (when, (*axes, msg.get('boost') is True, msg.get('brake') is True,
                                            msg.get('feed') is True, msg.get('fire') is True,
                                            scalar(msg.get('yaw',0)), scalar(msg.get('pitch',0)),
                                            posture), frame, seq, velocity)
                if self.members[uid] == NAV_SEAT:
                    self.navigation.input(uid, when, self.controls[uid][1])
                if ys or ps:
                    py, pp = self.step_deltas.get(uid, (0., 0.))
                    self.step_deltas[uid] = (max(-0.5, min(0.5, py + ys)), max(-0.5, min(0.5, pp + ps)))
            return
        value = msg.get('value') is True
        if op in ('targetMode', 'revive', 'heatMode'):
            if not self.free or self.cursor is not None or self.pending is not None:
                raise ValueError('请先进入自由训练并退出回放')
            if op == 'revive':
                self.world.revive()
            elif op == 'heatMode':
                mode = msg.get('value', msg.get('heatMode', msg.get('mode')))
                self.world.set_heat_mode(mode)
            else:
                mode = msg.get('value', msg.get('targetMode', msg.get('mode')))
                if mode not in ('static', 'patrol', 'spin'):
                    raise ValueError('无效靶车模式')
                self.world.target_mode = mode
        elif op in ('reset', 'timing', 'practiceBall'):
            if op == 'timing' and msg.get('timing') not in ('free','match'):
                raise ValueError('计时模式无效')
            if op == 'practiceBall' and (not self.free or type(msg.get('value')) is not bool
                                          or self.cursor is not None or self.pending is not None):
                raise ValueError('请先进入自由训练并退出回放')
            free = msg['timing']=='free' if op=='timing' else self.free
            ball = free and (value if op=='practiceBall' else bool(self.world.ball))
            rebuild = ball != bool(self.world.ball)
            if rebuild:
                # Build first. A failed rebuild leaves the current room intact.
                try:
                    candidate = self.rebuild_world(free, ball)
                except Exception as exc:
                    LOG.exception('Could not rebuild practice field')
                    raise ValueError('自由训练道具加载失败，当前场地未改变') from exc
            self.finish_record()
            self.replay(False)
            if rebuild:
                self.world = candidate
            self.free = self.world.free = free
            if op != 'reset':
                self.restore_archive()
            if not rebuild:
                try:
                    self.world.reset()
                except Exception:
                    LOG.exception('In-place reset failed, rebuilding world')
                    self.world = self.rebuild_world(free, ball)
            if self.next_performance and self.world.match:
                for driver, choice in self.next_performance.items():
                    self.world.match.select(self.members[driver], *choice)
            self.next_performance.clear()
            self.bind_navigation()
            self.round_id += 1
            self.paused = False
            self.fault = None
            self.clear_inputs()
        elif op == 'relief' and self.world.field == 'ul3' and type(msg.get('value')) is bool:
            self.pending_relief = value
            self.pending_seats = self.world.seat_profiles if self.profile == 'mixed' else None
            self.pending_profile = self.profile
            self.pending = self.world.field
        elif op == 'field' and msg.get('field') in FIELDS:
            self.pending_seats = (self.world.seat_profiles if self.profile == 'mixed'
                                  and msg['field'] == self.world.field else None)
            self.pending = msg['field']
            self.pending_profile = self.profile
        elif op == 'lineup' or (op == 'profile' and ('teamProfiles' in msg or 'seatProfiles' in msg)):
            count = len(self.world.carts)
            if ('teamProfiles' in msg) == ('seatProfiles' in msg):
                raise ValueError('请选择对称阵容或逐席阵容')
            seats = msg.get('seatProfiles')
            if 'teamProfiles' in msg:
                team = msg['teamProfiles']
                if not isinstance(team, (list, tuple)) or len(team) != count // 2:
                    raise ValueError('阵容与当前场地的席位数不符')
                seats = team * 2
            if seats is None:
                raise ValueError('缺少阵容')
            self.pending_seats = lineup('mixed', count, seats)
            self.pending_profile = 'mixed'
            self.pending = self.world.field
        elif op == 'profile':
            lineup(msg.get('profile'), len(self.world.carts))
            self.pending_seats = None
            self.pending_profile = msg['profile']
            self.pending = self.world.field
        elif op == 'pause':
            if self.fault:
                raise ValueError('请重置本局以恢复运行')
            if self.cursor is not None and not value and self.cursor >= self.timestamps[-1]:
                self.cursor = 0.
            self.paused = value
            self.clear_inputs()
        elif op == 'record':
            self.start_record() if value else self.finish_record()
        elif op == 'replay':
            self.replay(value)
        elif op == 'seek' and self.cursor is not None:
            self.cursor = scalar(msg.get('t'), 0, self.timestamps[-1])
        else:
            raise ValueError("请求当前不可用")
        if self.pending or op == 'pause':
            self.navigation.check(self, when)

    def advance(self, now, steps):
        self.navigation.check(self, now)
        if self.fault or self.pending or self.loading or not self.members or not self.world:
            return
        for car in getattr(self.world, 'heavies', ()):
            car.vr.watchdog(now)
        if self.cursor is not None:
            if self.paused:
                return
            self.cursor = min(self.timestamps[-1], self.cursor + steps*PERIOD)
            if self.cursor >= self.timestamps[-1]:
                self.paused = True
            return
        if self.paused or (not self.navigation.driver and not any(s >= 0 for s in self.members.values())):
            if self.armor_subscribers:
                self._update_armor(self.armor_subscribers, self.world.tick * PERIOD, frozen_wall_s=now)
            return
        # None is an unoccupied seat. An occupied seat with expired input brakes.
        moves = [None if self.free else STOP] * len(self.world.carts)
        for uid, seat in self.members.items():
            if seat < 0:
                continue
            moves[seat] = STOP
            if getattr(self.world.carts[seat], "drive_locked", False):
                continue
            ys, ps = self.step_deltas.pop(uid, (0., 0.))
            vis = seat in self.vision_seats
            if uid in self.controls:
                when, values, frame, seq, velocity = self.controls[uid]
                if now-when < .25:
                    if steps > 0 and not self.world.ended and not (seat == NAV_SEAT and self.navigation.driver):
                        self.input_seq[uid] = seq
                    if (velocity or ys or ps or frame != 'chassis' or vis) and steps > 0:
                        moves[seat] = (*values, ys / steps, ps / steps, frame, vis)
                        if velocity:
                            moves[seat] += (True,)
                    else:
                        moves[seat] = values
                elif vis:
                    moves[seat] = (*STOP, False, False, 0., 0., None, 0., 0., 'chassis', True)
            elif vis:
                moves[seat] = (*STOP, False, False, 0., 0., None, 0., 0., 'chassis', True)
        seats = self.armor_subscribers.keys() | self.armor_assist_seats
        for _ in range(steps):
            if not self.world.ended:
                if self._profile_ticks:
                    started = time.monotonic()
                controls = moves.copy()
                now_s = self.world.tick * PERIOD
                if self.realtime and self.default_policy:
                    camera = self.navigation.engagement_policy._vision
                    if camera is not None and camera.render_due(now_s):
                        camera.finish_capture()
                        if self._profile_ticks:
                            self._peak_vision = max(self._peak_vision, time.monotonic() - started)
                nav = self.navigation.step(self.world, moves[NAV_SEAT], realtime=self.realtime)
                if self.navigation.driver and self.world.profile == 'sentry':
                    nav = self.world.carts[NAV_SEAT].navigation_control(nav)
                controls[NAV_SEAT] = nav
                if seats:
                    self._update_armor(seats, now_s)
                    for seat in self.armor_assist_seats:
                        vision = self.armor_visions[seat]
                        if self.assist_hook is not None and vision is not None:
                            # Aim assist owns the original 14 fields only.
                            move = controls[seat]
                            aimed = self.assist_hook(self.world, seat, vision, move[:14] if move else move, now_s)
                            controls[seat] = (*aimed, True) if move and len(move) > 14 else aimed
                self.world.step(controls)
                if self._profile_ticks:
                    self._peak_tick = max(self._peak_tick, time.monotonic() - started)
                if self.recording and self.world.tick % 16 == 0:
                    self.frames.append(self.world.frame())
                    # Bound memory even when a free session runs all day.
                    if self.free and self.frames[-1]['t'] - self.frames[0]['t'] >= 420:
                        self.finish_record()
                        self.notices.put('已保存 7 分钟录像，自由训练继续')
            if self.world.ended:
                self.navigation.cancel()
                self.paused = True
                self.finish_record()
                self.clear_inputs()
                break

    def publish(self):
        self.seq += 1
        if self.fault:
            # Invalid physics/telemetry (including NaN) cannot be serialized.
            # Keep the last good snapshot and the reset channel available.
            payload = json.loads(self.packet)
            payload.update(seq=self.seq, error=self.fault, paused=True, loading=self.loading, hz=0,
                           debugLocks=self.debug_locks.status())
            payload.pop('navigation', None)
            self.packet = json.dumps(payload, ensure_ascii=False, separators=(',',':'))
            return
        frame = dict(cars=[],t=0,zones=[],scores=[None,None],ended=False,targetMode='static')
        legacy = False
        limit = self.world.duration if self.world else duration(self.loading)
        if self.cursor is not None:
            pos = max(0, bisect_right(self.timestamps, self.cursor)-1)
            frame = self.archive["frames"][pos]
            legacy = self.archive['version'] not in CONTROL_ZONE_VERSIONS
            if legacy:
                # Keep the archived file intact. Its practice circles and scores
                # do not correspond to the 2027 control regions.
                limit = None
                frame = dict(frame,zones=[],scores=[None,None],ended=False)
        elif self.world:
            frame = self.world.frame()
        drivers = {s:uid for uid,s in self.members.items() if s>=0}
        payload = dict(frame, targetMode=frame.get('targetMode', 'static'),
                       heatMode=frame.get('heatMode', 'standard'),
                       type='state', room=self.room_id, debugLocks=self.debug_locks.status(),
                       profiles=self.flash.catalog, flash=self.flash.snapshot[1], chassis=getattr(self.world, 'chassis', None),
                       seatProfiles=self.world.seat_profiles if self.world else [],
                       chassisByProfile=self.world.chassis_by_profile if self.world else {},
                       vehicleRev=self.vehicle_rev, vehicles=self.world.vehicles if self.world else {},
                       relief=self.world.relief if self.world else False, field=self.world.field if self.world else self.loading,
                       ready=self.world is not None, loading=self.loading, error=self.fault, profile=self.profile,
                       seq=self.seq, roundId=self.round_id, duration=limit, free=self.free, legacy=legacy, paused=self.paused, hz=self.hz,
                       mode='replay' if self.cursor is not None else ('record' if self.recording else 'drive'),
                       replayTime=round(self.cursor or 0.,3), hasReplay=self.archive is not None,
                       replayDuration=self.timestamps[-1] if self.cursor is not None else 0.,
                       cars=[dict(c, profile=self.world.seat_profiles[c['i']], driver=drivers.get(c['i']),
                                  inputSeq=self.input_seq.get(drivers.get(c['i']))) for c in frame['cars']])
        if payload['ready'] and not self.loading:
            if self.cursor is None:
                for seat in self.armor_subscribers.keys() | self.armor_assist_seats:
                    camera = self.armor_visions.get(seat)
                    if camera is not None:
                        snapshot = camera.hud_snapshot()
                    else:
                        snapshot = dict(meta=dict(enabled=True, ready=False, renderer_ok=False,
                                                  profile=self.world.seat_profiles[seat],
                                                  failed=seat in self.armor_visions),
                                        detections=[], track=dict(valid=False))
                    snapshot['assist'] = seat in self.armor_assist_seats
                    payload['cars'][seat]['armorVision'] = snapshot
            if self.cursor is None and self.next_performance:
                payload['nextPerformance'] = {self.members[k]: v for k, v in self.next_performance.items()}
            if self.world and getattr(self.world, 'rune', None) is not None and self.cursor is None:
                payload['powerRune'] = self.world.rune.state()
                # The requested switch is independent of any tracker telemetry.
                for car in payload['cars']:
                    if self.world.supports_rune_vision(car['i']):
                        car['runeVision'] = car['i'] in self.vision_seats
            else:
                payload['powerRune'] = rune_display(payload['field'], self.world.profile, frame['t'])
            if has_navigation(self.world):
                own = frame['cars'][NAV_SEAT].get('referee') if self.cursor is None else None
                payload['navigation'] = self.navigation.status(own)
        self.packet = json.dumps(payload, ensure_ascii=False, separators=(',',':'), allow_nan=False)

    def fail(self, message):
        LOG.exception("Room suspended")
        self.navigation.cancel()
        self.clear_inputs()
        self.fault = message
        self.paused = True
        self.loading = None
        self.errors.put((None, message))
        self.publish()

    def run(self):
        self.realtime = True
        last = freq = broadcast = time.monotonic()
        ticks = 0
        try:
            while not self.stop.is_set():
                if self.pending:
                    try:
                        self.load()
                    except Exception:
                        self.fail("场地初始化失败，请重置本局")
                    last = freq = broadcast = time.monotonic()
                    ticks = 0
                # Block on the command queue, not a polling loop. HTTP flash,
                # a new driver and the shutdown sentinel all wake this thread.
                first = None
                if self.room_id != 'default' and not self.members and not self.navigation.driver:
                    self.hz = 0
                    self.publish()
                    first = self.queue.get()
                    if self.stop.is_set():
                        if first[1].get('type') == '_flash':
                            first[1]['result'].cancel()
                        break
                    last = freq = time.monotonic()
                    broadcast = last - FRAME_PERIOD
                    ticks = 0
                previous_round = self.round_id
                for index in range(128):
                    try:
                        uid, msg, when = first if first and index == 0 else self.queue.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        self.command(uid, msg, when)
                    except (ValueError, OverflowError, TypeError) as e:
                        if msg.get('type') == 'reset':
                            self.fail("本局重置失败，请重试或检查服务器日志")
                        else:
                            self.errors.put((uid,str(e)))
                    except Exception:
                        self.fail("房间操作异常，请重置本局")
                now = time.monotonic()
                if self.round_id != previous_round:
                    # Publish the settled spawn frame before charging any time
                    # to the new round, including time spent resetting physics.
                    last = freq = now
                    ticks = self.hz = 0
                    broadcast = now - 2 * FRAME_PERIOD
                before = self.world.tick if self.world else 0
                interval = FRAME_PERIOD if self.members else 1/30
                # A newly enabled tree has no decision yet. Its first published
                # branch and activity must both come from the first control tick.
                driver = self.navigation.driver
                starting = not self.paused and getattr(driver, 'bt', None) is not None and driver.board is None
                if not starting and now-broadcast >= interval:
                    try:
                        self.publish()
                    except Exception:
                        self.fail("仿真状态异常，请重置本局")
                    # Send due states before a potentially expensive sensor tick.
                    broadcast = max(now-interval/2, broadcast+interval)
                steps = min(3 if self.members else 12, int((now-last)/PERIOD))
                if steps:
                    last = max(last+steps*PERIOD, now-.035)
                    try:
                        if not self.fault:
                            self.advance(now, steps)
                    except Exception as exc:
                        self.fail(str(exc) if isinstance(exc, RuntimeError) and str(exc)
                                  else "仿真运行异常，请重置本局")
                    if self.world:
                        ticks += self.world.tick - before
                if now-freq >= 1:
                    self.hz = round(ticks/(now-freq))
                    freq, ticks = now, 0
                    if self._profile_ticks and self.members and now >= self._next_report:
                        scanner = self.navigation.sensors.scanner if self.navigation.sensors else None
                        LOG.info('Room %d Hz peak ms tick=%.2f vision=%.2f scan=%.2f',
                                 self.hz, 1000*self._peak_tick, 1000*self._peak_vision,
                                 1000*scanner.peak_scan if scanner else 0.)
                        if scanner:
                            scanner.peak_scan = 0.
                        self._peak_tick = self._peak_vision = 0.
                        self._next_report = now + 5.
                # Count the work just done against this tick. With six cars
                # a fixed sleep after every solve can accumulate a backlog.
                deadline = last + PERIOD if starting else min(last + PERIOD, broadcast + interval)
                delay = deadline - time.monotonic() if self.members else .015
                if delay > 0:
                    self.stop.wait(delay)
        finally:
            self.navigation.cancel()
            try:
                self.finish_record()
            finally:
                self.close_vision()
