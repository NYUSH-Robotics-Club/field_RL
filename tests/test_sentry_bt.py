"""Deterministic decisions and UL3 simulation contracts."""
from dataclasses import replace
import json
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from arena import sentry, terrain
from arena.bt_engine import (Action, Condition, Cooldown, Fallback, Inverter,
                             ReactiveFallback, ReactiveSequence, Sequence, Status)
from arena.cross_referee import Referee, supply_centers
from arena.navigation import Navigator
from arena.sentry_bt import NullEngagementPolicy, SentryBehaviorTree, SentryBlackboard
from arena.session import Room
from arena.world import STOP, World


class EngineTests(unittest.TestCase):
    def test_preemption_halts_and_resets_sequence(self):
        events = []
        def enter(board):
            events.append('enter')
            return Status.SUCCESS

        child = Sequence('route', Action('enter', enter),
                         Action('move', lambda b: Status.RUNNING, lambda: events.append('halt')))
        root = ReactiveFallback('root', Condition('stop', bool), child)
        for _ in range(2):
            self.assertIs(root.tick(False), Status.RUNNING)
            self.assertEqual((root.active_branch, root.active_node), ('route', 'move'))
        self.assertIs(root.tick(True), Status.SUCCESS)
        self.assertEqual(root.active_node, 'stop')
        self.assertIs(root.tick(False), Status.RUNNING)
        self.assertEqual(events, ['enter', 'halt', 'enter'])

    def test_reactive_sequence_and_memory_fallback(self):
        first = Mock(return_value=False)
        work = ReactiveSequence('guarded', Condition('allowed', bool),
                                Action('wait', lambda b: Status.RUNNING))
        root = Fallback('root', Condition('ready', first), work)
        self.assertIs(root.tick(True), Status.RUNNING)
        self.assertIs(root.tick(False), Status.FAILURE)
        first.assert_called_once()
        self.assertIs(root.tick(True), Status.RUNNING)
        self.assertEqual(first.call_count, 2)

    def test_cooldown_and_inverter(self):
        child = Inverter('invert', Condition('busy', bool))
        gate = Cooldown('delay', child, 2.)
        self.assertIs(gate.tick(True, 1.), Status.FAILURE)
        self.assertIs(gate.tick(False, 1.), Status.SUCCESS)
        gate.halt()
        self.assertIs(gate.tick(False, 2.999), Status.FAILURE)
        self.assertEqual(gate.active_node, 'delay')
        self.assertIs(gate.tick(False, 3.), Status.SUCCESS)


class SupplyTests(unittest.TestCase):
    def setUp(self):
        spec = dict(scoring={}, armor=dict(plates=[]),
                    robot=dict(hp=400, ammo_initial=200, heat_max=100, heat_cooling_per_s=10))
        self.ref = Referee(spec)
        for i in range(4):
            self.ref.register(i, 'small')
            self.ref.hp[i] = 300.
        self.red, self.blue = supply_centers()
        self.positions = [self.red, self.blue, self.blue, self.red]

    def sample(self, ms):
        self.ref.tick(ms)
        self.ref.update_zones(self.positions, [0, 0, 1, 1], ms)

    def test_mirrored_centers_rate_cap_and_team_isolation(self):
        for relief in (False, True):
            layout = terrain.spawns('ul3', relief=relief)
            self.assertEqual(supply_centers(relief), (layout[0][:2], layout[3][:2]))
        self.sample(0)
        self.sample(99)
        self.assertEqual(self.ref.hp[0], 300)
        self.sample(100)
        self.sample(100)
        self.assertEqual(self.ref.hp[0], 304)
        self.sample(1000)
        self.assertEqual(list(self.ref.hp.values()), [340, 300, 340, 300])
        self.assertTrue(self.ref.snapshot(2)['healing'])
        self.assertFalse(self.ref.snapshot(3)['in_supply_zone'])
        self.sample(3000)
        self.assertEqual(self.ref.hp[2], 400)
        self.assertFalse(self.ref.snapshot(2)['healing'])

    def test_damage_delay_death_and_revive(self):
        ref = self.ref
        ref.last_damage_ms[0] = 100
        ref.hp[2] = 0.
        for ms in (100, 1000, 1099):
            self.sample(ms)
            self.assertTrue(ref.snapshot(0)['under_fire'])
            self.assertFalse(ref.snapshot(0)['healing'])
        self.sample(1100)
        self.assertEqual(ref.hp[0], 304)
        self.assertFalse(ref.snapshot(0)['under_fire'])
        self.assertEqual(ref.snapshot(0)['last_damage_ms'], 100)
        self.assertEqual(ref.hp[2], 0.)
        self.assertFalse(ref.snapshot(2)['healing'])
        ref.revive(0)
        self.assertIsNone(ref.snapshot(0)['last_damage_ms'])

    def test_empty_refill_needs_uninterrupted_stay(self):
        self.ref.ammo[0] = 0
        self.ref.ammo[2] = 12
        self.sample(0)
        self.positions[0] = (0., 0.)
        self.sample(900)
        self.positions[0] = self.red
        self.sample(1000)
        self.sample(1999)
        self.assertEqual(self.ref.ammo[0], 0)
        self.sample(2000)
        self.assertEqual((self.ref.ammo[0], self.ref.ammo[2]), (200, 12))


class DecisionTests(unittest.TestCase):
    def setUp(self):
        self.tree = SentryBehaviorTree()
        self.board = SentryBlackboard(hp=400, max_hp=400, ammo=100, heat=0,
            in_supply_zone=False, healing=False, under_fire=False, match_active=True,
            now_s=10., team='red', center_available=True, center_owner=None,
            center_active=(), nav_state='planning', pose=(0., 0., 0.))

    def decide(self, **changes):
        return self.tree.tick(replace(self.board, **changes))

    def test_priority_latch_and_gate(self):
        self.assertEqual(self.decide(hp=161).goal, 'center')
        self.assertTrue(self.decide(hp=160, under_fire=True).spin_evade)
        self.assertEqual(self.tree.root.active_branch, 'retreat_heal')
        self.assertEqual(self.decide(hp=180).goal, 'supply')
        self.assertTrue(self.decide(hp=359, in_supply_zone=True).hold)
        self.assertEqual(self.decide(hp=360).goal, 'center')
        self.assertEqual(self.decide(ammo=0).goal, 'supply')
        self.assertIsNone(self.decide(hp=0).goal)
        self.assertIsNone(self.decide(match_active=False, ammo=0).goal)
        self.assertEqual(self.tree.root.active_node, 'brake')

    def test_center_and_patrol(self):
        self.assertEqual(self.decide(center_owner='blue').goal, 'center')
        self.assertEqual(self.decide(center_owner='red', center_active=('red', 'blue')).goal, 'center')
        self.assertEqual(self.decide(center_owner='red', center_active=('red',)).goal, 'patrol')
        self.assertEqual(self.decide(center_available=False).goal, 'patrol')

    def test_observer_needs_no_opponent_or_physics_access(self):
        own = dict(hp=200, max=400, ammo=1, heat=90, in_supply_zone=False,
                   healing=False, under_fire=False)
        snapshot = Mock(return_value=own)
        world = SimpleNamespace(ended=False, teams=[0], referee=SimpleNamespace(snapshot=snapshot),
            league=SimpleNamespace(zones=[dict(id='center', owner=None, active=[])]))
        board = SentryBlackboard.observe(world, 0, 42., 'driving', (1., 2., 3.))
        snapshot.assert_called_once_with(0)
        for summary in (None, {'visible': 5}):
            self.assertEqual(self.tree.tick(replace(board, perception=summary)).goal, 'center')
        self.assertEqual(NullEngagementPolicy().evaluate(world, 0, board, 42.), {'active': False})


@unittest.skipUnless(sentry.INSTALLED and sentry.SHOOTER_INSTALLED, 'Sentry assets missing')
class AutonomousNavigationTests(unittest.TestCase):
    def test_live_heal_and_return_to_center(self):
        w = World('ul3', profile='sentry', relief=True)
        ref = w.referee
        nav = Navigator(w, 'autonomous')
        self.assertEqual(nav.route, 'center')
        self.assertEqual(nav.clearances, [])
        self.assertEqual(nav.grid.supply, ref.supply_centers[0])
        self.assertTrue(ref.snapshot(0)['in_supply_zone'])
        for _ in range(800):
            w.step([nav.control()] + [STOP]*5)
        self.assertFalse(ref.snapshot(0)['in_supply_zone'])
        self.assertEqual(nav.state, 'driving')
        ref.hp[0] = 160
        ref.last_damage_ms[0] = w.tick * 2
        for _ in range(1500):
            command = nav.control()
            self.assertEqual(nav.route, 'supply')
            self.assertEqual(nav.goal, nav.grid.supply)
            if nav.state == 'holding':
                break
            if ref.snapshot(0)['under_fire'] and nav.state == 'driving':
                self.assertGreater(command[2], 0.)
            w.step([command] + [STOP]*5)
        self.assertTrue(ref.snapshot(0)['in_supply_zone'])
        self.assertEqual(nav.state, 'holding')
        for _ in range(3100):
            if ref.hp[0] >= 360:
                break
            command = nav.control()
            self.assertEqual(command, STOP)
            self.assertEqual(nav.status()['bt_node'], 'hold_supply')
            w.step([command] + [STOP]*5)
        self.assertEqual(ref.hp[0], 360)
        self.assertNotEqual(nav.control(), STOP)
        self.assertEqual(nav.route, 'center')
        self.assertEqual(nav.goal, nav.grid.center)
        ref.hp[0] = 0.
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.status()['bt_branch'], 'stop')
        ref.revive(0)
        self.assertEqual(len(nav.control()), 5)
        w.league.finished = True
        self.assertEqual(nav.control(), STOP)
        self.assertEqual(nav.status()['bt_node'], 'brake')

    def test_identical_scans_hide_other_cart_pose_changes(self):
        w = World('ul3', profile='sentry')
        nav = Navigator(w, 'autonomous')
        first = nav.control()
        self.assertNotEqual(first, STOP)
        # Between sensor frames the only new information would be a direct
        # read of another vehicle's position. A hidden move must have no effect.
        other = w.carts[3].qpos_adr
        w.data.qpos[other:other+2] = w.data.qpos[:2]
        with patch.object(nav.scanner, 'scan', side_effect=AssertionError('unexpected scan')):
            self.assertEqual(nav.control(), first)
        self.assertEqual(nav.route, 'center')

    def test_room_plugin_and_legacy_controls(self):
        policy = Mock()
        policy.evaluate.return_value = dict(active=True, yaw=.1, pitch=.2, yaw_step=.001,
                                            pitch_step=-.002, target_id=None)
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder, profile='sentry', engagement_policy=policy)
            room.load()
            room.command('driver', dict(type='_join'), 0.)
            room.command('driver', dict(type='seat', i=0), 0.)
            cmd = dict(type='navigation', seat=0, enabled=True, mode='autonomous')
            room.command('driver', cmd, 0.)
            car = room.world.carts[0]
            with patch.object(car, 'drive', wraps=car.drive) as drive:
                room.advance(.01, 1)
                controls = drive.call_args.args[1:]
            self.assertEqual(controls[5:], (False, False, .1, .2, None, .001, -.002, 'chassis', False))
            policy.evaluate.assert_called_once_with(room.world, 0, room.navigation.driver.board, 0.)
            room.publish()
            nav = json.loads(room.packet)['navigation']
            self.assertEqual((nav['bt_state'], nav['bt_branch'], nav['bt_node']),
                             ('RUNNING', 'center', 'go_center'))
            self.assertTrue(nav['in_supply_zone'])
            self.assertFalse(nav['healing'])
            for mode in ('hold', 'center', 'patrol', 'supply'):
                room.command('driver', dict(cmd, mode=mode), .02)
                self.assertEqual(len(room.navigation.driver.control()), 5)
            policy.evaluate.assert_called_once()
            room.command('driver', cmd, .03)
            room.command('driver', dict(type='input', brake=True), .04)
            self.assertIsNone(room.navigation.driver)

    def test_sample_rejected_and_static_exclusions_preserved(self):
        with self.assertRaises(ValueError):
            Navigator(World('ul3'), 'autonomous')
        w = World('ul3', profile='sentry')
        nav = Navigator(w, 'autonomous')
        for sign in (1, -1):
            for y in (.8, 3.46):
                w.data.qpos[:2] = (-2.5*sign, y*sign)
                self.assertEqual(nav.control(), STOP)
                self.assertEqual(nav.state, 'unsafe')
