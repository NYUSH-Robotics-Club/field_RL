"""Official page numbers use the PDF reader's 1-based page counter."""
import json
import math
import tempfile
import unittest
from contextlib import closing
from types import SimpleNamespace

import numpy as np

from arena import cross, rmul, terrain
from arena.cross_referee import Referee
from arena.league import League
from arena.nav_session import NavigationSlot, SentryDriver
from arena.session import Room
from arena.world import NEUTRAL, STOP, World
from server import ALLOWED


class RoundTests(unittest.TestCase):
    def setUp(self):
        self.ref = Referee(cross.shooter_definition())
        self.start()

    def start(self, field='ul3', profile='cross'):
        self.teams = [0, 1] if field == 'ul1' else [0, 0, 0, 1, 1, 1]
        self.game = League(field)
        self.ref.reset(self.game, self.teams, profile)
        self.m = self.ref.match
        for i in range(len(self.teams)):
            self.ref.register(i, 'small')
        self.xy = [(0., 2.)] * len(self.teams)

    def sample(self, ms, *points):
        self.xy[:len(points)] = points
        self.ref.tick(ms)
        self.ref.update_zones(self.xy, self.teams, ms)
        self.m.settle()

    def test_tables_3_2_through_3_5_and_4_2(self):
        for profile in ('sentry', 'cross'):
            self.start(profile=profile)
            rows = [(s.stats.number, s.stats.hp, s.stats.watts, s.stats.allowance,
                     s.stats.heat, s.stats.cooling, s.stats.speed) for s in self.m.seats]
            self.assertEqual(rows[:3], rows[3:])
            self.assertEqual(sorted(rows[:3]), [(1,100,50,0,0,0,0), (3,350,75,0,88,24,25),
                                                (7,400,100,750,260,30,25)])
            self.assertEqual(rows[0][0], 7 if profile == 'sentry' else 3)
            self.start('ul1', profile)
            self.assertEqual(self.game.scores, {})
            self.assertEqual(self.ref.ammo, {0:200, 1:200})
            self.assertEqual(self.m.seats[0].stats, rmul.Attributes('infantry',3,200,120,200,80,12,25))
        self.start()
        self.m.select(0, 'power', 'burst')
        self.assertEqual(self.m.seats[0].stats, rmul.Attributes('infantry',3,300,90,0,230,14,25))
        self.assertEqual(self.ref.hp[0], 300)
        with self.assertRaises(ValueError):
            self.m.select(0, 'hp', 'cooling')
        self.ref.tick(1)
        with self.assertRaises(ValueError):
            self.m.select(3, 'hp', 'cooling')

    def test_supply_fig_3_6_and_grace(self):
        for x, y, expected in [(-6,2,True),(-3.5,4,True),(-3.499,3,False),(-4,1.999,False),
                               (-5.4,3.8,False),(-5.26,3.56,True),(-5.31,3.56,False)]:
            self.assertEqual(rmul.supply(x, y), expected)
        self.xy[3] = (3.5,-2)
        self.sample(0, (-3.5,2), (4,-3))
        self.assertEqual([i for i in self.ref.hp if self.ref.in_supply_zone[i]], [0,3])
        self.sample(2000, (0,2))
        self.assertFalse(self.ref.snapshot(0)['in_supply_zone'])
        self.assertTrue(self.ref.snapshot(0)['supply_active'])
        self.sample(2001)
        self.assertFalse(self.ref.snapshot(0)['supply_active'])
        with self.assertRaises(ValueError):
            self.m.exchange(0, 1)

    def test_no_combat_delay_or_clock_heal_multiplier(self):
        for gap, gain in [(0,100),(199,100),(200,132),(399,132),(400,200)]:
            self.start()
            self.game.scores['red'] -= gap
            self.sample(240000, (-4,3), (-5,3))
            self.ref.hp[1] = 100
            self.m.impact(1, 20, 3)
            self.ref.shot(1, 'small', 24, 240000)
            self.sample(241000)
            self.assertEqual(self.ref.hp[1], 80+gain)
            self.assertEqual(self.ref.ammo[1], 749)
        self.ref.hp[0] = 100
        self.game.scores['red'] = 600
        for ms in range(241100, 242001, 100):
            self.sample(ms)
        self.assertEqual(self.ref.hp[0], 188)  # 87.5 HP, no per-tick drift
        self.sample(245000)
        self.assertEqual(self.ref.hp[0],350)

    def test_table_3_11_periodic_and_one_time_coins(self):
        for second in range(1,301):
            self.game.step([])
            total = 200 + sum(amount for t,amount in [(61,200),(121,200),(181,300),(241,300)] if second >= t)
            self.assertEqual(self.game.coins, dict(red=total,blue=total))
        self.start()
        self.game.scores['red'] = 401
        self.game.deaths([0])
        self.assertEqual(self.game.coins, dict(red=400,blue=200))
        self.game.scores['red'] = 401
        self.game.deaths([0]*21)
        self.assertEqual(self.game.coins, dict(red=600,blue=200))
        self.assertEqual(self.game.recovery(1), (.25,1))

    def test_exchange_is_team_shared_and_seat_specific(self):
        self.sample(0, (-4,3), (-5,3), (-4.5,3))
        for lots in [0,-1,1.5,True,21]:
            with self.assertRaises(ValueError):
                self.m.exchange(0, lots)
        self.assertEqual(self.m.exchange(0, 12),120)
        self.assertEqual(self.m.exchange(2, 8),8)
        self.assertEqual(self.game.coins, {'red':0,'blue':200})
        self.ref.ammo[1] = 0
        self.sample(5000)
        self.assertEqual(self.ref.ammo[1],0)
        with self.assertRaises(ValueError):
            self.m.exchange(1,1)
        self.start('ul1')
        with self.assertRaises(ValueError):
            self.m.exchange(0,1)

    def test_buy_ammo_lots_balance_and_activation(self):
        r = self.ref
        self.assertFalse(r.snapshot(0)['can_buy_ammo'])
        with self.assertRaises(ValueError):
            r.buy_ammo(0, 0, 10, 0)
        self.sample(0, (-4,3), (-4,3), (-4,3), (4,-3))
        before = r.frame(self.teams)
        offer = before['cars'][0]
        self.assertTrue(offer['can_buy_ammo'])
        self.assertEqual((offer['buy_ammo_pack'], offer['buy_ammo_cost'], offer['team_gold']), (10,10,200))
        for amount in (True, 0, -10, 5, 11, 10., '10', None, 210):
            with self.subTest(amount=amount), self.assertRaises(ValueError):
                r.buy_ammo(0, 0, amount, 0)
        for seat, team in [(1,0),(2,0),(3,0),(0,1),(True,0),(-1,0)]:
            with self.assertRaises(ValueError):
                r.buy_ammo(seat, team, 10, 0)
        self.assertEqual(r.frame(self.teams), before)
        self.assertEqual(r.buy_ammo_cost(0, 100, 0), 100)
        self.assertEqual(r.buy_ammo(0, 0, 100, 0), 100)
        self.assertEqual(r.snapshot(0)['ammo_max'], 100)
        self.assertEqual(r.ammo[0], 100)
        self.assertEqual(r.snapshot(1)['team_gold'], 100)
        self.assertEqual(before['team_gold'], dict(red=200,blue=200))
        self.sample(2000, (0,0), (0,0), (0,0), (0,0))
        r.buy_ammo(0, 'red', 100, 2000)
        self.assertFalse(r.snapshot(0)['can_buy_ammo'])
        with self.assertRaises(ValueError):
            r.buy_ammo(0, 0, 10, 2000)
        self.assertEqual(self.game.coins, dict(red=0,blue=200))
        self.assertEqual(r.ammo[0], 200)
        self.sample(2001, (0,0), (0,0), (0,0), (0,0))
        with self.assertRaises(ValueError):
            r.buy_ammo(3, 1, 10, 2001)

    def test_buy_revive_charges_remaining_progress_and_preserves_locks(self):
        r = self.ref
        self.m.seats[1].permanent_heat = True
        self.m.impact(1, 400, 3)
        self.m.settle()
        self.assertEqual(r.buy_revive_cost(1, 0), 50)
        self.sample(999)
        self.assertEqual(r.snapshot(1)['buy_revive_cost'], 50)
        self.sample(1000)
        self.game.coins['red'] = 39
        self.assertFalse(r.snapshot(1)['can_buy_revive'])
        with self.assertRaises(ValueError):
            r.buy_revive(1, 0, 1000)
        self.assertEqual((r.hp[1], self.game.coins['red']), (0,39))
        self.game.coins['red'] = 40
        self.assertTrue(r.snapshot(1)['can_buy_revive'])
        for seat, team in [(1,1),(0,0)]:
            with self.assertRaises(ValueError):
                r.buy_revive(seat, team, 1000)
        self.assertEqual(r.buy_revive(1, 0, 1000), 40)
        after = r.snapshot(1)
        self.assertEqual((after['team_gold'],after['hp'],after['ammo'],after['shield_s']), (0,80,750,30))
        self.assertFalse(after['limp_home'] or after['can_buy_revive'] or after['respawn_s'])
        self.assertTrue(after['weak'] and after['permanent_lock'])
        self.assertEqual(self.m.impact(1, 80, 3), 0)
        self.assertEqual(self.game.scores['red'], 590)
        self.sample(1020, (0,0), (-4,3))
        self.assertFalse(self.m.immune(1) or self.m.seats[1].weak or r.can_fire(1))
        self.m.impact(1, 80, 3)
        self.m.settle()
        self.assertEqual(r.buy_revive_cost(1, 1020), 100)

    def test_recovery_gates_and_mirrored_supply(self):
        self.game.scores['blue'] = 410
        self.m.impact(3, 350, 0)
        self.m.settle()
        self.sample(100, (0,0), (0,0), (0,0), (-4,3))
        self.assertEqual(self.ref.snapshot(3)['buy_revive_cost'], 40)
        self.assertFalse(self.ref.in_supply_zone[3])
        self.m.seats[3].power_until = 200
        self.assertFalse(self.ref.snapshot(3)['limp_home'])
        self.m.modules(3, offline=True)
        self.sample(200)
        self.assertFalse(self.ref.snapshot(3)['limp_home'])
        with self.assertRaises(ValueError):
            self.ref.buy_revive(3, 1, 200)
        self.m.modules(3)
        self.sample(220, (0,0), (0,0), (0,0), (4,-3))
        self.assertEqual(self.ref.hp[3], 70)
        self.assertTrue(self.m.eligible(3))
        self.m.red(3)
        self.m.settle()
        self.assertFalse(self.ref.snapshot(3)['limp_home'])
        with self.assertRaises(ValueError):
            self.ref.buy_revive(3, 1, 220)
        self.game.finished = True
        for field in ('ul3','ul1'):
            if field == 'ul1':
                self.start(field)
            self.assertFalse(self.ref.snapshot(0)['can_buy_ammo'])
            with self.assertRaises(ValueError):
                self.ref.buy_ammo(0, 0, 10, 0)
            with self.assertRaises(ValueError):
                self.ref.buy_revive(0, 0, 0)

    def test_respawn_weak_and_immunity_are_independent(self):
        r, m = self.ref, self.m
        r.heat[1], r.ammo[1], m.buffer[1] = 20, 17, 1
        self.game.observe([(0,0,0)], 0, seats=[1])
        m.impact(1, 400, 3)
        m.settle()
        self.assertEqual((self.game.scores['red'], r.heat[1], m.buffer[1]),(590,0,60))
        self.assertFalse(self.game._until)
        self.sample(4999)
        self.assertEqual(r.hp[1], 0)
        self.sample(5000)
        self.assertEqual((r.hp[1],r.ammo[1]),(80,17))
        self.assertFalse(m.eligible(1))
        self.assertFalse(r.can_fire(1))
        self.sample(34999)
        self.assertEqual(m.impact(1, 20, 3), 0)
        self.sample(35000)
        self.assertFalse(m.eligible(1))
        self.assertEqual(m.impact(1, 80, 3), 80)
        m.settle()
        self.assertEqual(r.snapshot(1)['respawn_s'],10)
        self.sample(45000)
        self.sample(45020, (0,2),(-4,2))
        self.assertTrue(m.eligible(1))
        self.assertFalse(m.immune(1))
        self.assertTrue(r.can_fire(1))

    def test_gap_after_death_and_symmetric_terminal_step(self):
        for score, seconds in [(410,4),(210,3)]:
            self.start()
            self.game.scores['red'] = score
            self.m.impact(1,400,3)
            self.m.settle()
            self.assertEqual(self.ref.snapshot(1)['respawn_s'], seconds)
        self.start()
        self.game.scores = dict(red=10,blue=10)
        self.m.impact(1,400,3)
        self.m.impact(3,350,1)
        self.m.settle()
        self.assertTrue(self.game.finished)
        self.assertEqual(self.m.result(), (None,'draw'))

    def test_table_2_1_total_remaining_hp_counts_only_live_robots(self):
        self.m.modules(0, offline=True)
        self.assertEqual(self.ref.hp[0], 350)
        self.assertEqual(self.ref.frame(self.teams)['hp'], [500, 850])
        self.assertEqual(self.m.result(), ('blue', 'hp'))
        self.m.modules(0)
        self.assertEqual(self.m.result(), (None, 'draw'))
        self.start('ul1')
        self.m.modules(0, offline=True)
        self.assertEqual(self.ref.team_hp(self.teams), [200, 200])
        self.assertFalse(self.game.finished)

    def test_respawn_at_home_starts_at_twenty_percent(self):
        self.m.impact(1, 400, 3)
        self.m.settle()
        self.sample(5000, (0, 2), (-4, 3))
        self.assertEqual(self.ref.hp[1], 80)
        self.assertTrue(self.m.eligible(1))
        self.assertFalse(self.m.immune(1))
        self.sample(5100)
        self.assertEqual(self.ref.hp[1], 90)

    def test_figs_3_9_and_3_10_buffs(self):
        self.sample(0, (-2.5,.8), (2.5,-.8), (-4,3))
        self.assertEqual(self.m.impact(0,20,3), 15)
        self.assertEqual(self.m.impact(1,20,3), 15)
        self.sample(2001, (0,2), (0,2), (-3,3.4))
        self.assertEqual(self.m.impact(0,20,3), 20)
        self.sample(3000, (-5,3), (0,2), (-2,3.4))
        self.assertEqual(self.ref.snapshot(2)['cooling_s'], 60)
        self.sample(4000, (0,0))
        self.sample(5000, (-2,3.4))
        self.assertEqual(self.ref.snapshot(0)['cooling_s'], 0)
        self.sample(8001, (-5,3))
        self.assertEqual(self.ref.snapshot(0)['cooling_s'], 0)
        self.sample(9000, (-2,3.4))
        self.ref.heat[0] = 80
        self.sample(10000)
        self.assertEqual(self.ref.heat[0],44)
        self.sample(69000)
        self.assertEqual(self.ref.snapshot(0)['cooling_per_s'], 24)

    def test_ul1_damage_heal_and_zero_end(self):
        self.start('ul1')
        self.ref.hp[0] = 184
        self.assertEqual(self.m.impact(1,20,0), 20)
        self.assertEqual(self.ref.hp[0],194)
        self.m.impact(1,2)
        self.assertEqual(self.ref.hp[0],194)
        self.m.impact(1,20,0)
        self.assertEqual(self.ref.hp[0],200)
        self.m.impact(1,200,0)
        self.m.settle()
        self.assertTrue(self.game.finished)
        self.assertEqual(self.m.result(),('red','hp'))
        self.assertEqual(self.m.attack,[198,0])
        self.assertEqual(self.ref.snapshot(1)['respawn_s'],0)

    def test_end_hierarchies(self):
        self.assertEqual(self.m.result(), (None,'draw'))
        self.ref.hp[0] -= 1
        self.assertEqual(self.m.result(), ('blue','hp'))
        self.m.attack[0] = 50
        self.assertEqual(self.m.result(), ('red','damage'))
        self.game.scores['red'] -= 1
        self.assertEqual(self.m.result(), ('blue','control'))
        self.game.forfeit('blue')
        self.assertEqual(self.m.result(), ('red','forfeit'))
        self.start('ul1')
        self.assertEqual(self.m.result(), (None,'draw'))
        self.ref.shot(0,'small',25,1)
        self.assertEqual(self.m.result(), ('red','shots'))
        self.ref.shot(1,'small',25,2)
        self.assertEqual(self.m.result(), ('red','first_shot'))
        self.m.impact(0,2)
        self.ref.tick(3)
        self.m.impact(1,2)
        self.assertEqual(self.m.result(), ('blue','first_loss'))
        self.m.impact(1,2)
        self.assertEqual(self.m.result(), ('red','hp'))

    def test_power_fig_3_13(self):
        self.start('ul1')
        self.m.power(0,420,100)
        self.assertEqual(self.m.buffer[0],30)
        self.m.power(0,420,200)
        self.assertEqual(self.m.buffer[0],0)
        self.assertEqual(self.m.seats[0].power_until,5200)
        self.m.power(0,0,300)
        self.assertEqual(self.m.buffer[0],12)
        self.ref.tick(5199)
        self.assertEqual(self.ref.snapshot(0)['power_cut_s'],.001)
        self.ref.tick(5200)
        self.assertEqual(self.ref.snapshot(0)['power_cut_s'],0)

    def test_table_3_9_and_fig_3_12_independent_locks(self):
        for speed, end in [(25,0),(25.01,15000),(29.99,15000),(30,20000),(34.99,20000),(35,float('inf'))]:
            self.start('ul1')
            self.ref.shot(0, 'small', speed, 0)
            self.assertEqual(self.m.seats[0].speed_until,end)
        self.start('ul1')
        self.ref.heat[0] = 70
        self.ref.shot(0,'small',25,0)
        self.assertTrue(self.ref.can_fire(0))
        self.ref.shot(0,'small',26,0)
        self.assertTrue(self.ref.snapshot(0)['video_blocked'])
        self.ref.tick(99)
        self.assertEqual(self.ref.heat[0],90)
        self.ref.tick(100)
        self.assertEqual(self.ref.heat[0],88.8)
        self.ref.tick(7500)
        self.assertFalse(self.ref.snapshot(0)['video_blocked'])
        self.assertFalse(self.ref.can_fire(0))
        self.ref.tick(15000)
        self.assertTrue(self.ref.can_fire(0))
        self.ref.heat[0] = 170
        self.ref.shot(0,'small',25,15000)
        self.ref.tick(45000)
        self.assertTrue(self.ref.snapshot(0)['permanent_lock'])

    def test_manual_cards_module_events_and_r45(self):
        self.sample(0, (4,-3))
        self.sample(3000)
        self.assertEqual(self.m.seats[0].yellows, 0)
        self.sample(3020)
        self.assertEqual(self.ref.hp[0],297)
        self.assertEqual(self.ref.hp[1],380)
        self.assertEqual(self.m.attack[1],78)
        self.sample(13020)
        self.assertEqual(self.ref.hp[0],192)
        self.sample(23020)
        self.assertTrue(self.ref.snapshot(0)['ejected'])
        self.sample(33020)
        self.assertEqual(self.ref.hp[0],0)
        self.m.modules(1,failed=2,speed_offline=True)
        self.assertFalse(self.ref.can_fire(1))
        before = self.ref.hp[1]
        self.sample(33500)
        self.assertEqual(self.ref.hp[1],before-8)
        self.m.modules(1,offline=True)
        self.sample(34000)
        self.assertEqual(self.ref.hp[1],before-28)
        self.assertEqual(self.m.impact(1,20,3),0)

    def test_heavy_match_events(self):
        self.sample(0, (0,2), (0,2), (-4,3))
        self.assertTrue(self.m.immune(2))
        self.m.exchange(2, 4)
        self.assertFalse(self.ref.can_fire(2))
        with self.assertRaises(ValueError):
            self.m.workbench(2, True, at_bench=False)
        self.m.workbench(2, True, at_bench=True)
        self.assertFalse(self.m.immune(2))
        self.assertFalse(self.ref.can_fire(2))  # This fixture still has a small projectile registered.
        self.ref.track(2,'large')
        self.ref.shot(2,'large',16.5,0)
        self.assertEqual((self.ref.hp[2],self.ref.max[2],self.ref.heat[2]),(100,450,100))
        self.assertEqual(self.m.seats[2].stats,rmul.UPGRADED)
        self.assertFalse(self.m.large_blocked(2))
        self.m.modules(2,packet_loss=.05)
        self.assertTrue(self.m.large_blocked(2))
        self.m.modules(2)
        self.ref.tick(3999)
        self.assertFalse(self.m.large_blocked(2))
        self.ref.tick(4000)
        self.assertTrue(self.m.large_blocked(2))
        self.ref.shot(2,'large',16.5,4000)
        self.m.impact(2,200,3)
        self.m.settle()
        self.ref.tick(6999)
        self.assertFalse(self.m.large_blocked(2))
        self.ref.tick(7000)
        self.assertTrue(self.m.large_blocked(2))

    def test_large_speed_boundaries(self):
        for speed, end in [(16.5,0),(18.15,15000),(18.16,20000),(19.8,20000),(19.81,float('inf'))]:
            self.start()
            self.sample(0,(0,2),(0,2),(-4,3))
            self.m.exchange(2,2)
            self.m.workbench(2,True,at_bench=True)
            self.ref.track(2,'large')
            self.ref.shot(2,'large',speed,0)
            self.assertEqual(self.m.seats[2].speed_until,end)

    def test_yellow_durations_red_and_pause_respawn(self):
        self.m.yellow()
        self.assertTrue(all(s.yellows == 0 for s in self.m.seats))
        self.assertEqual(self.m.seats[0].blind_until, 2000)
        self.m.yellow(1)
        self.assertEqual(self.m.seats[0].blind_until, 4000)
        self.assertEqual(self.m.seats[1].penalty_until, 2000)
        self.ref.hp[1] = 1
        self.m.yellow(1)
        self.assertEqual(self.ref.hp[1], 1)
        self.m.impact(1, 2)
        self.m.settle()
        self.ref.tick(2000)
        self.m.modules(1,offline=True)
        self.ref.tick(6000)
        self.assertEqual(self.ref.snapshot(1)['respawn_s'],3)
        self.m.modules(1)
        self.ref.tick(9000)
        self.assertEqual(self.ref.hp[1],80)
        self.m.red(1)
        self.m.settle()
        self.ref.tick(30000)
        self.assertEqual(self.ref.hp[1],0)
        self.m.linked(0,True)
        self.ref.tick(40000)
        self.assertEqual(self.m.seats[0].yellows,0)
        self.ref.tick(40001)
        self.assertEqual(self.m.seats[0].yellows,1)
        self.m.linked(0,False)
        self.ref.tick(65000)
        self.assertEqual(self.m.seats[0].yellows,1)

    def test_series_special_cases(self):
        from arena.league import series_result
        self.assertEqual(series_result('ul3',(1,1),knockout=False),(None,'draw'))
        self.assertEqual(series_result('ul3',(1,1),knockout=True),(None,'extra_round'))
        self.assertEqual(series_result('ul1',(1,0),knockout=True),('red','wins'))
        self.assertEqual(series_result('ul1',(0,0),knockout=True,net_hp=([2,3],[3])),('blue','mean_net_hp'))
        self.assertEqual(series_result('ul1',(1,1),knockout=True,net_hp=([2,4],[3])),(None,'draw_lots'))

    def test_sentry_does_not_expect_refill(self):
        from dataclasses import replace
        from arena.sentry_bt import SentryBlackboard, SentryBehaviorTree
        board = SentryBlackboard(400,400,0,0,False,False,False,True,0,'red',True,None,(),
                                 'driving',(0,0,0),fixed_allowance=True)
        tree = SentryBehaviorTree()
        self.assertEqual(tree.tick(board).goal,'center')
        self.assertEqual(tree.tick(replace(board,weak=True)).goal,'supply')
        self.assertEqual(tree.tick(board).goal,'center')


class RecoveryTests(unittest.TestCase):
    def test_dark_moving_vehicle_cannot_contest_fire_or_take_damage(self):
        poses = [(0., -1.45, 0., math.pi/2), (0., 1.55, 0., -math.pi/2)]
        field = SimpleNamespace(build=terrain.build, spawns=lambda _: poses)
        w = World('ul3', field, profile='sentry')
        c, r = w.carts[0], w.referee
        lit = w.model.geom_rgba[c.led_geom_ids].copy()
        with closing(w.carts[1].armor_vision(1, camera_config={'latency_ms': 0})) as camera:
            self.assertGreater(camera.update(w.data, 0.).raw_detections, 0)
            w.match.impact(0, 400, 1)
            w.step([STOP, STOP])
            brake = w.model.dof_damping[c.wheel_dofs].copy()
            cmd = (1., 1., 1., True, False, True, True, 1., 1., None, .4, .4, 'turret', True)
            for _ in range(280):
                w.step([cmd, STOP])
                self.assertLessEqual(math.hypot(*w.data.qvel[:2]), .500001)
                self.assertLessEqual(abs(w.data.qvel[5]), 1.)
            self.assertTrue(c.disabled and c.limping)
            self.assertGreater(math.dist(poses[0][:2], w.data.qpos[:2]), .06)
            self.assertGreater(abs(w.data.qvel[5]), .1)
            self.assertEqual(camera.update(w.data, .56).raw_detections, 0)
            self.assertFalse(camera.hud_snapshot()['detections'])
            self.assertEqual(w.league.zones[1]['active'], [])
            self.assertEqual(len(w._occupants()), 1)
            self.assertEqual(w.match.impact(0, 20, 1), 0)
            self.assertEqual((r.hp[0], r.ammo[0], w.match.shots), (0,750,[0,0]))
            self.assertFalse(r.can_fire(0))
            for a, *_ in (*c.gimbal_actuators.values(), *c.shooter_actuators.values()):
                self.assertEqual(w.data.ctrl[a], 0.)
            np.testing.assert_allclose(w.model.geom_rgba[c.led_geom_ids], [[.12,.13,.15,1.]]*8)
            for idle in (NEUTRAL, STOP, None, (1,1,1,True,True), (*NEUTRAL,True,True,1,1)):
                w.step([idle, STOP])
                self.assertFalse(c.limping)
                np.testing.assert_array_equal(w.data.ctrl[c.chassis_motors], 0.)
                np.testing.assert_array_equal(w.model.dof_damping[c.wheel_dofs], brake)
            for _ in range(400):
                w.step([NEUTRAL, STOP])
            self.assertLess(math.hypot(*w.data.qvel[:2]), .02)
            w.step([cmd, STOP])
            self.assertTrue(c.limping)
            r.buy_revive(0, 0, w.match.now)
            self.assertFalse(c.disabled or c.limping)
            np.testing.assert_array_equal(w.model.geom_rgba[c.led_geom_ids], lit)
            self.assertGreater(camera.update(w.data, 1.4).raw_detections, 0)

    def test_drive_to_supply_finishes_timer_then_heals(self):
        for profile in ('cross', 'sentry', 'sample', 'heavy'):
            with self.subTest(profile=profile):
                w = World('ul3', seat_profiles=[profile]+['cross']*5)
                c, r = w.carts[0], w.referee
                lit = w.model.geom_rgba[c.led_geom_ids].copy()
                w.data.qpos[:2] = (-4.75,1.65)
                for _ in range(40):
                    w.step([STOP]*6)
                self.assertFalse(r.in_supply_zone[0])
                r.hp[0] = 0
                w.step([STOP]*6)
                self.assertTrue(r.snapshot(0)['limp_home'])
                for _ in range(800):
                    w.step([(-1.,0.,0.,True,False,True,True)] + [STOP]*5)
                    if w.alive(0):
                        break
                    self.assertTrue(c.disabled and c.limping)
                    self.assertLessEqual(math.hypot(*w.data.qvel[:2]), .500001)
                self.assertTrue(r.in_supply_zone[0] and w.eligible(0))
                self.assertFalse(c.disabled or c.limping or w.match.seats[0].weak)
                self.assertEqual(w.match.immune(0), profile == 'heavy')
                self.assertEqual(r.hp[0], r.max[0]//5)
                self.assertEqual(w.league.coins['red'], 200)
                np.testing.assert_array_equal(w.model.geom_rgba[c.led_geom_ids], lit)
                if profile == 'cross':
                    r.buy_ammo(0, 0, 10, w.match.now)
                if profile in ('sentry','cross'):
                    self.assertTrue(r.can_fire(0))
                else:
                    self.assertFalse(r.snapshot(0)['can_buy_ammo'])
                    with self.assertRaises(ValueError):
                        r.buy_ammo(0, 0, 10, w.match.now)
                peak = 0.
                for _ in range(550):
                    w.step([(1.,0.,0.,True,False)]+[STOP]*5)
                    peak = max(peak, math.hypot(*w.data.qvel[:2]))
                self.assertGreater(r.hp[0], r.max[0]//5)
                self.assertGreater(peak, .55)

    def test_parked_death_inside_supply_does_not_skip_timer(self):
        w = World('ul3', profile='cross')
        w.referee.hp[0] = 0
        for _ in range(300):
            w.step([STOP]*6)
        self.assertTrue(w.referee.in_supply_zone[0])
        self.assertFalse(w.alive(0) or w.carts[0].limping)
        np.testing.assert_array_equal(w.data.ctrl[w.carts[0].motors], 0.)
        self.assertGreater(w.referee.snapshot(0)['respawn_s'], 4)

    def test_autonomous_sentry_limp_and_heal(self):
        w = World('ul3', profile='sentry')
        slot = NavigationSlot()
        slot.bind(w)
        driver = SentryDriver(w, slot.sensors, slot.tracker, 'autonomous')
        def advance():
            w.step([driver.control()]+[STOP]*5)
        for _ in range(1200):
            advance()
        self.assertFalse(w.referee.in_supply_zone[0])
        w.match.impact(0, 400, 3)
        advance()
        moved = False
        for _ in range(6500):
            advance()
            self.assertEqual(driver.bt.decision.goal, 'supply')
            if not w.alive(0):
                moved |= w.carts[0].limping and math.hypot(*w.data.qvel[:2]) > .1
                self.assertLessEqual(math.hypot(*w.data.qvel[:2]), .500001)
            if w.referee.in_supply_zone[0]:
                break
        self.assertTrue(moved)
        self.assertTrue(w.eligible(0) and w.referee.in_supply_zone[0])
        for _ in range(60):
            advance()
        self.assertEqual(driver.bt.root.active_node, 'hold_supply')
        self.assertGreater(w.referee.hp[0], 80)


class RoomTests(unittest.TestCase):
    def test_shop_authority_live_state_and_leds(self):
        self.assertTrue({'buyAmmo','buyRevive'} <= ALLOWED)
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3', folder, profile='cross')
            room.load()
            w = room.world
            def command(uid, op, **args):
                room.command(uid, dict(type=op, **args), 0)
            for uid, seat in [('host',1), ('guest',0), ('blue',3), ('watch',-1)]:
                command(uid, '_join')
                command(uid, 'seat', i=seat)
            with self.assertRaises(ValueError):
                command('host', 'buyAmmo', seat=0)
            command('guest', 'buyAmmo')
            command('blue', 'buyAmmo', amount=30, seat=3)
            self.assertEqual(w.league.coins, dict(red=190,blue=170))
            for key, value in [('paused',True), ('cursor',0), ('loading','ul3'), ('pending','ul1')]:
                old = getattr(room,key)
                setattr(room,key,value)
                with self.assertRaises(ValueError):
                    command('guest', 'buyAmmo')
                setattr(room,key,old)
            w.referee.hp[0] = w.referee.hp[1] = 0
            room.advance(0, 1)
            for uid, seat in [('watch',0), ('blue',0), ('guest',1), ('host',3), ('host',True), ('host',-1)]:
                with self.assertRaises(ValueError):
                    command(uid,'buyRevive',seat=seat)
            with self.assertRaises(ValueError):
                command('guest','buyAmmo')
            self.assertTrue(w.carts[0].disabled)
            command('host','buyRevive',seat=0)
            self.assertFalse(w.carts[0].disabled)
            command('host','buyRevive')
            room.publish()
            packet = json.loads(room.packet)
            self.assertEqual(packet['referee']['team_gold'], dict(red=90,blue=170))
            seat = packet['cars'][0]['referee']
            self.assertEqual((seat['team_gold'], seat['ammo'], seat['hp']), (90,10,70))
            self.assertTrue(seat['can_buy_ammo'])
            self.assertFalse(seat['limp_home'] or seat['weak'] or seat['can_buy_revive'])
            command('host','timing',timing='free')
            for op in ('buyRevive','buyAmmo'):
                with self.assertRaises(ValueError):
                    command('guest',op)

    def test_seat_commands_and_recorded_frames(self):
        self.assertTrue({'performance','exchange'} <= ALLOWED)
        with tempfile.TemporaryDirectory() as folder:
            room = Room('ul3',folder,profile='cross')
            room.load()
            for user, seat in [('a',0), ('b',1)]:
                room.command(user, dict(type='_join'),0)
                room.command(user, dict(type='seat',i=seat),0)
            before = room.world.frame()
            cmd = dict(type='exchange',seat=0,lots=2)
            with self.assertRaises(ValueError):
                room.command('b',cmd,0)
            room.command('a',cmd,0)
            room.publish()
            packet = json.loads(room.packet)
            self.assertEqual(packet['referee']['coins']['red'],180)
            self.assertEqual(before['referee']['coins']['red'],200)
            self.assertEqual(packet['cars'][0]['referee']['ammo'],20)
            room.command('a',dict(type='performance',seat=0,chassis='power',launcher='burst'),0)
            self.assertEqual(room.world.referee.max[0],350)
            room.command('a',dict(type='reset'),0)
            self.assertEqual(room.world.referee.max[0],300)
            self.assertEqual(room.world.frame()['cars'][0]['power_limit_w'],90)
            room.command('a',dict(type='timing',timing='free'),0)
            self.assertIsNone(room.world.match)
            with self.assertRaises(ValueError):
                room.command('a',cmd,0)
            self.assertEqual(room.world.referee.ammo[0],500)

    def test_world_cut_uses_round_ticks_and_duel_freezes(self):
        w = World('ul1',profile='sentry')
        self.assertEqual(w.power_limit_w,120)
        w.match.seats[0].power_until = 100
        w.step([(1,0,0,True,False),STOP])
        self.assertTrue((w.data.ctrl[w.carts[0].chassis_motors] == 0).all())
        w.referee.hp[1] = 0
        w.step([STOP,STOP])
        self.assertEqual(w.result,('red','hp'))
        frozen = w.frame()
        w.step([STOP,STOP])
        self.assertEqual(w.frame(),frozen)


def serve_shop_fixture():
    """Drive only the defeat event from stdin, on the physics thread."""
    import asyncio
    import sys
    import threading
    from aiohttp.test_utils import TestServer
    from server import application

    defeat = threading.Event()

    class FixtureRoom(Room):
        def advance(self, now, steps):
            if defeat.is_set():
                defeat.clear()
                self.world.match.impact(0, self.world.referee.max[0], 3)
            super().advance(now, steps)

    async def run():
        with tempfile.TemporaryDirectory() as folder:
            async with TestServer(application(FixtureRoom('ul3', folder, profile='cross'))) as server:
                print(server.make_url('/'), flush=True)
                while await asyncio.to_thread(sys.stdin.readline):
                    defeat.set()

    asyncio.run(run())
