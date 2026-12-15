"""Positive channel audit for the entire navigation dependency closure."""
import ast
from dataclasses import fields, replace
from pathlib import Path
import re
import unittest

import numpy as np

from arena.nav_adapter import NavigationSensors
from arena.nav_packet import ChassisCalibration, SensorPacket
from arena.navigation import Navigator
from arena.world import STOP, World


ROOT = Path(__file__).resolve().parents[1] / 'arena'
CORE = {'navigation', 'nav_grid', 'nav_packet', 'nav_localization', 'nav_motion'}
# No scene-reading module can enter through a local helper with a different name.
LIBS = {'math', 'numpy', 'heapq'}
FORBIDDEN = re.compile(
    r'world_xyz|geom_|body_id|mesh_|xmat|xpos|qpos|qvel|qacc|mocap|'
    r'passage|platform|_bridge|_pad|spawns?|terrain|mujoco|'
    r'__import__|__dict__|__class__|__globals__|__getattribute__|'
    r'\b(model|data|simulator|truth|carts|opponents|vehicles|frame_pose)\b', re.I)
REFLECTION = set('getattr setattr delattr eval exec compile open globals locals vars dir '
                 'memoryview breakpoint __builtins__ load loadtxt fromfile memmap ctypes'.split())
ADAPTER = set('''world.field world.profile world.carts world.vehicles world.tick
    world.free world.duration world.ended world.league world.league.scores
    world.league.zones world.sample_placement car.wheel_rates car.gyro_z car.steer_angles car.steer_rates
    self.scanner self.scanner.scan_local self.scanner.profile self.scanner.offset
    self.mount self.frame self.calibration world.carts[SEAT].calibration'''.split())
SLOT = set('''room.controls room.controls.get room.controls.pop room.cursor room.fault
    room.loading room.members room.members.get room.paused room.pending room.step_deltas
    room.step_deltas.pop room.stop room.stop.is_set room.world room.world.ended msg.get
    world.league world.tick self.bind self.cancel self.driver self.driver.disable self.last
    self.owner self.round self.next_tick self.sensors self.sensors.read self.tracker self.tracker.control
    self.tracker.enable self.tracker.status self.tracker.disable observer.status result.update
    room.world.profile world.referee self.world self.engagement_policy self.driver.control
    tracker.arrivals tracker.disable tracker.enable self.board self.bt self.bt.decision
    self.bt.decision.goal self.bt.decision.spin_evade self.bt.root self.bt.root.active_branch
    self.bt.root.active_node self.bt.status self.bt.status.name self.bt.tick self.engagement
    self.engagement.get self.policy self.policy.evaluate self._with_overrides overrides.get
    SentryBlackboard.observe decision.goal decision.hold decision.spin_evade packet.t
    nav.arrivals nav.command nav.control nav.disable nav.enable nav.fsm nav.mode nav.move
    nav.observe nav.path nav.path.clear nav.pose nav.state p.x p.y p.yaw'''.split())


def require(ok, node):
    if not ok:
        raise AssertionError(f'line {node.lineno}: {ast.unparse(node)}')


def audit(source, module):
    tree = ast.parse(source)
    parents = {child: node for node in ast.walk(tree) for child in ast.iter_child_nodes(node)}
    adapter = module == 'nav_adapter'
    slot = module == 'nav_session'
    imports = {'.'+name for name in CORE} | {'dataclasses'}
    if adapter:
        imports = {'.world', '.cart', '.sentry', '.lidar', '.nav_packet'}
    if slot:
        imports = {'.nav_adapter', '.nav_packet', '.navigation', '.sentry_bt'}
    seat_bound = False
    for node in ast.walk(tree):
        if isinstance(node, ast.Name) and node.id == 'SEAT' and not isinstance(node.ctx, ast.Load):
            require(module == 'nav_packet' and not seat_bound and
                    ast.unparse(parents[node]) == 'SEAT = 0' and parents[node] in tree.body, node)
            seat_bound = True
        if isinstance(node, ast.alias) and (node.asname or node.name) == 'SEAT':
            require(ast.unparse(parents[node]).startswith('from .nav_packet import ') and
                    node.name == 'SEAT' and node.asname is None, node)
        if isinstance(node, ast.arg):
            require(node.arg != 'SEAT', node)
        if isinstance(node, ast.MatchMapping):
            require(node.rest != 'SEAT', node)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.MatchAs,
                             ast.MatchStar, ast.ExceptHandler)):
            require(node.name != 'SEAT', node)
        if isinstance(node, ast.Attribute):
            require(node.attr != 'SEAT', node)
        if isinstance(node, ast.Import):
            require(not (slot or adapter) and all(n.name in LIBS for n in node.names), node)
        if isinstance(node, ast.ImportFrom):
            path = '.'*node.level + (node.module or '')
            require(path in imports and all(n.name != '*' for n in node.names), node)
            allowed = {'.world': 'PERIOD', '.lidar': 'Scanner', '.cart': 'Cart',
                       '.sentry': 'SentryCart', 'dataclasses': 'dataclass'}
            if path in allowed:
                require([n.name for n in node.names] == [allowed[path]], node)
        if isinstance(node, (ast.Name, ast.Attribute, ast.arg, ast.alias, ast.Constant)):
            token = (node.id if isinstance(node, ast.Name) else
                     node.attr if isinstance(node, ast.Attribute) else
                     node.arg if isinstance(node, ast.arg) else
                     node.name if isinstance(node, ast.alias) else str(node.value))
            require(token not in REFLECTION and not token.startswith('__'), node)
            if not (adapter and token in ('carts', 'vehicles')):
                require(not FORBIDDEN.search(token), node)
            if not (adapter or slot):
                require(not re.search(r'world|scanner|league|room|sim_state|mjdata', token, re.I), node)
        if isinstance(node, ast.Attribute) and (adapter or slot):
            # Full expression check rejects aliases as well as direct access.
            require(ast.unparse(node) in (ADAPTER if adapter else SLOT), node)
        if adapter and isinstance(node, ast.Attribute):
            expression = ast.unparse(node)
            parent = parents[node]
            if expression == 'world.carts':
                require(ast.unparse(parent) == 'world.carts[SEAT]', node)
            if expression == 'world.league.zones':
                require(isinstance(parent, ast.comprehension) and
                        ast.unparse(parents[parent]) ==
                        "(z for z in world.league.zones if z['id'] == 'center')", node)
        if adapter and isinstance(node, ast.Subscript):
            require(ast.unparse(node) in {
                'world.carts[SEAT]', "z['id']", "zone['owner']", "zone['active']",
                "scores['red']", "scores['blue']", "self.scanner.profile['hz']"}, node)
        if adapter and isinstance(node, ast.Call):
            require(ast.unparse(node.func) in {
                'SensorPacket', 'Scanner', 'next', 'isinstance', 'str', 'int', 'available',
                'map', 'tuple', 'ValueError', 'self.scanner.scan_local'}, node)
            if ast.unparse(node.func) == 'self.scanner.scan_local':
                require(ast.unparse(node) == 'self.scanner.scan_local(SEAT)', node)
        if slot and isinstance(node, ast.Call):
            calls = {
                'self.tracker.control': 'self.sensors.read(world)',
                'nav.control': 'packet', 'nav.observe': 'packet', 'nav.command': 'packet',
                'self.policy.evaluate': 'self.world, SEAT, self.board, packet.t',
                'SentryBlackboard.observe': 'self.world, SEAT, packet.t, nav.state, (p.x, p.y, p.yaw)',
            }
            fn = ast.unparse(node.func)
            if fn in calls:
                require(ast.unparse(node) == f'{fn}({calls[fn]})', node)
        if isinstance(node, (ast.List, ast.Tuple)) and len(node.elts) >= 2:
            # No preloaded route or surveyed field coordinate pairs.
            try:
                pair = ast.literal_eval(node)
            except (SyntaxError, ValueError):
                continue
            if all(type(x) in (int, float) for x in pair):
                parent = parents[node]
                unit_step = (module == 'nav_grid' and isinstance(parent, ast.Tuple) and
                             isinstance(parents[parent], ast.Assign) and
                             ast.unparse(parents[parent].targets[0]) == '_MOVES' and
                             len(pair) == 2 and all(type(x) is int and abs(x) <= 1 for x in pair))
                center = module == 'navigation' and ast.unparse(parent) == 'CENTER = (0.0, 0.0)'
                prior = (module == 'nav_localization' and
                         ast.unparse(parents[node]) == 'np.diag([4.0, 4.0, 500.0])')
                empty_xy = module == 'nav_grid' and ast.unparse(parents[node]) == 'np.empty((0, 2))'
                require(unit_step or center or prior or empty_xy, node)
    if module == 'nav_packet' and not seat_bound:
        raise AssertionError('Missing fixed sample seat')
    if adapter:
        calibration = [ast.unparse(parents[node]) for node in ast.walk(tree)
                       if isinstance(node, ast.Attribute) and node.attr == 'calibration'
                       and isinstance(node.ctx, ast.Store)]
        require(calibration == ['self.calibration = world.carts[SEAT].calibration'], tree.body[0])
        # Only one access to the known placement, guarded at the source.
        placement = [node for node in ast.walk(tree) if isinstance(node, ast.IfExp)
                     and ast.unparse(node.body) == 'world.sample_placement']
        if len(placement) != 1 or source.count('world.sample_placement') != 1:
            raise AssertionError('Expected exactly one placement access')
        require(ast.unparse(placement[0].test) == 'world.tick == 0 and self.frame < 0', placement[0])
        # Pin the projection too. A permitted field cannot carry an aliased
        # object, a different seat or additional metadata into the estimator.
        packet, = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                   and ast.unparse(n.func) == 'SensorPacket']
        require(ast.unparse(packet) == (
            "SensorPacket(t, tuple(map(float, car.wheel_rates)), car.gyro_z, self.mount, "
            "xyz, placement, phase, None if world.free else world.duration - t, "
            "zone['owner'], tuple(zone['active']), (scores['red'], scores['blue']) if scores else None, self.calibration, "
            "tuple(map(float, car.steer_angles)) if isinstance(car, SentryCart) else (), "
            "tuple(map(float, car.steer_rates)) if isinstance(car, SentryCart) else ())"
        ), packet)


class Isolation(unittest.TestCase):
    def test_all_helpers_and_room_boundary(self):
        modules = {p.stem for p in ROOT.glob('nav*.py')}
        self.assertEqual(modules, CORE | {'nav_adapter', 'nav_session'})
        for module in modules:
            with self.subTest(module=module):
                audit((ROOT / (module+'.py')).read_text(), module)
        self.assertEqual([f.name for f in fields(SensorPacket)],
                         't wheel_rates gyro_z mount xyz placement phase remaining owner active scores calibration steer_angles steer_rates'.split())
        self.assertEqual(Navigator.control.__annotations__['packet'], SensorPacket)

    def test_reject_direct_and_aliased_leaks(self):
        for snippet in (
                'm = world.model', 'd = w.data', 'm = something; a = m.geom_xpos',
                'a = x.geom_aabb', 'b = alias.mesh_vert', 'a = d.qpos[0]', 'r = d.xmat',
                'a = w.spawns', 'a = world.spawns', 'others = w.carts[1:]',
                "p = scan['world_xyz']", "getattr(x, 'qp'+'os')", 'from . import terrain',
                'import mujoco as n', 'import arena.terrain as m', 'from .hidden import route',
                'from .world import World as W', 'import os as math', 'np.load(path)',
                'a = np.array((-4.75, 2.72, 0., 0.)).reshape(-1, 2)', 'a = [-4.75, 2.72, 0., 0.]', 'a = np.array([1, 2, 3, 4])',
                'SEAT = 1', 'SEAT += 1', 'def read(SEAT): pass', 'import math as SEAT',
                'a = (-4.75, 2.72)', "a = 'red_passage'", "a = 'blue_passage'",
                "a = 'red_platform'", "a = 'blue_platform'"):
            with self.subTest(snippet=snippet), self.assertRaises(AssertionError):
                audit(snippet, 'nav_grid')
        for override in ('SEAT = 1', 'SEAT = 0', 'SEAT += 1'):
            with self.subTest(override=override), self.assertRaises(AssertionError):
                audit((ROOT/'nav_packet.py').read_text()+'\n'+override, 'nav_packet')
        for snippet in ('a = world; a.carts[SEAT]', 'world.carts[1:]', 'world.carts[0].body_id',
                        'a = world.league; b = a.zones', "zone['x']", 'world.frame()',
                        'self.scanner.scan(SEAT)', 'self.scanner.scan_local(1)',
                        '_, car, *rest = world.carts', 'alias = world.league.zones', 'SEAT = 2',
                        'car.qpos_adr', 'x = world.sample_placement', 'world.data.qvel'):
            with self.subTest(snippet=snippet), self.assertRaises(AssertionError):
                audit((ROOT/'nav_adapter.py').read_text()+'\n'+snippet, 'nav_adapter')

    def test_physical_channel_sources(self):
        world = ast.parse((ROOT/'world.py').read_text())
        placement, = [n for n in ast.walk(world) if isinstance(n, ast.If)
                      and any(isinstance(stmt, ast.Assign) and
                              ast.unparse(stmt.targets[0]) == 'self.sample_placement' for stmt in n.body)]
        self.assertEqual([ast.unparse(n) for n in placement.body],
                         ['x, y, _, yaw = self.spawns[0]', 'self.sample_placement = (x, y, yaw)'])
        cart = ast.parse((ROOT/'cart.py').read_text())
        assignments = {ast.unparse(n.targets[0]): ast.unparse(n.value)
                       for n in ast.walk(cart) if isinstance(n, ast.Assign)}
        self.assertEqual(assignments['self.calibration'],
                         'replace(SAMPLE_CHASSIS, max_linear_mps=self.profile.max_linear_mps, '
                         'max_angular_radps=self.profile.max_angular_radps)')
        self.assertEqual(assignments['SAMPLE_CHASSIS'], 'load_calibration()')
        loader, = [n for n in cart.body if isinstance(n, ast.FunctionDef) and n.name == 'load_calibration']
        self.assertEqual([ast.unparse(n) for n in loader.body], [
            "path = _PROFILE_DIR / 'sample-chassis.json'",
            "return ChassisCalibration(**json.loads(path.read_text(encoding='utf-8')))"])
        self.assertEqual(assignments['self.gyro_z'], 'float(data.qvel[self.qvel_adr + 5])')
        self.assertEqual(assignments['self.wheel_rates'], "np.einsum('ij,ij->i', rates, axes)")
        self.assertEqual(assignments['rates'], 'data.qvel[self._wheel_vels].reshape(4, 4)[:, 1:]')
        self.assertEqual(assignments['self._wheel_vels'], 'slice(self.qvel_adr + 6, self.qvel_adr + 22)')
        sentry = ast.parse((ROOT/'sentry.py').read_text())
        feedback = {ast.unparse(target): ast.unparse(n.value)
                    for n in ast.walk(sentry) if isinstance(n, ast.Assign) for target in n.targets}
        self.assertEqual(feedback['self.gyro_z'], 'float(data.qvel[self.qvel_adr + 5])')
        self.assertEqual(feedback['self.wheel_rates[:]'], 'data.actuator_velocity[self.motors]')
        self.assertEqual(feedback['self.steer_angles[j]'], 'float(data.qpos[pos])')
        self.assertEqual(feedback['self.steer_rates[j]'], 'float(data.qvel[vel])')
        scanner = ast.parse((ROOT/'lidar.py').read_text())
        branch, = [n for n in ast.walk(scanner) if isinstance(n, ast.If)
                   and ast.unparse(n.test) == 'local']
        self.assertEqual(ast.unparse(branch.body[0]),
                         'xyz = self.directions[valid] * dist[valid, None] @ _rotation(self.mount_q).T')
        self.assertEqual(ast.unparse(branch.body[-1]), 'return xyz')

    def test_packets_are_detached_and_replayable_without_simulation(self):
        w = World('ul3')
        sensors = NavigationSensors(w)
        packets = []
        for _ in range(101):
            packet = sensors.read(w)
            self.assertIs(type(packet), SensorPacket)
            self.assertEqual(packet.placement is not None, w.tick == 0)
            for field in fields(packet):
                value = getattr(packet, field.name)
                if field.name == 'calibration':
                    self.assertIs(type(value), ChassisCalibration)
                    self.assertEqual([f.name for f in fields(value)], [
                        'body_height_m', 'footprint_radius_m', 'wheel_radius_m', 'forward_gain',
                        'left_gain', 'max_linear_mps', 'max_angular_radps'])
                    self.assertTrue(all(type(getattr(value, f.name)) in (int, float)
                                        for f in fields(value)))
                elif isinstance(value, np.ndarray):
                    self.assertEqual(field.name, 'xyz')
                    self.assertIsNone(value.base)
                    self.assertFalse(value.flags.writeable)
                    self.assertEqual(value.shape[1], 3)
                    self.assertEqual(value.dtype, np.float64)
                else:
                    for item in value if isinstance(value, tuple) else (value,):
                        self.assertIn(type(item), (int, str, float, type(None)))
            packets.append(packet)
            w.step([(.7, .1, .3, True, False)] + [STOP]*5)
        self.assertTrue(any(p.gyro_z and any(p.wheel_rates) for p in packets))
        nav = Navigator()
        with self.assertRaises(TypeError):
            nav.control(w)
        del w, sensors
        nav.enable()
        for packet in packets:
            nav.control(packet)
        self.assertEqual(nav.scans, 4)
        self.assertGreater(nav.pose.matches, 0)
        with self.assertRaises(ValueError):
            nav.control(replace(packets[-1], placement=(0., 0., 0.)))
