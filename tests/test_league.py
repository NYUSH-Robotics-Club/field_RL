"""Clock and score tests using synthetic, eligible robot positions only."""
import unittest

from arena.league import League, duration

RED = ("red", 0., 0.)
BLUE = ("blue", 0., 0.)
ALL_RED = [("red", -2.5, .8), RED, ("red", 2.5, -.8)]


class LeagueTests(unittest.TestCase):
    def setUp(self):
        self.game = League("ul3")

    @property
    def center(self):
        return self.game.zones[1]

    def advance(self, count, *positions):
        for _ in range(count):
            self.game.step(positions)

    def test_phase_duration_and_scope(self):
        self.assertEqual([duration(f) for f in ("ul1","ul3","uc")], [120,300,420])
        with self.assertRaises(ValueError):
            duration("other")
        for field in ("ul1", "uc"):
            game = League(field)
            game.step([RED])
            self.assertEqual((game.zones, game.scores), ([], {}))
            self.assertIsNone(game.winner)
            self.assertFalse(game.finished)

    def test_geometry_no_training_circles(self):
        self.assertEqual(self.game.scores, {"red":600,"blue":600})
        self.assertEqual([(z['x'],z['y'],z['w'],z['h']) for z in self.game.zones],
                         [(-2.5,.8,1.2,1.2), (0.,0.,3.,3.), (2.5,-.8,1.2,1.2)])
        self.advance(10, (0,0.,-2.3),(1,0.,2.3))
        for z in self.game.zones:
            self.assertEqual((z['red'],z['blue'],z['owner'],z['active']), (0,0,None,[]))
        self.game.step([(0,-3.1,.2),(1,1.5,-1.5),(0,3.1,-.2)])
        self.assertEqual([z['active'] for z in self.game.zones], [['red'],['blue'],['red']])

    def test_same_team_holds_after_five_seconds(self):
        initial = self.center
        self.advance(4, RED, ("red",1.,1.))
        self.assertEqual((self.center['red'],self.center['owner']), (4,None))
        self.advance(1, RED)
        self.assertEqual((self.center['red'],self.center['owner']), (5,'red'))
        five_scores = self.game.scores
        self.advance(3, RED)
        self.assertEqual(self.game.scores, {'red':600,'blue':597})
        self.assertEqual(self.center['red'],5)
        self.assertEqual(initial['red'],0)
        self.assertEqual(five_scores['blue'],600)
        self.assertIsNone(self.game.winner)

    def test_contested_existing_control_reverses_after_grace(self):
        self.advance(5,RED)
        self.advance(3,RED,BLUE)
        self.assertEqual(self.center['active'],['red','blue'])
        self.assertEqual(self.game.scores['blue'],597)
        self.advance(2,BLUE)
        self.assertEqual((self.center['red'], self.center['blue']), (5,0))
        self.advance(4,BLUE)
        self.assertEqual((self.center['red'],self.center['owner']), (1,'red'))
        self.advance(1,BLUE)
        self.assertEqual((self.center['red'],self.center['blue'],self.center['owner']), (0,0,None))
        self.advance(5,BLUE)
        self.assertEqual((self.center['blue'], self.center['owner']), (5,'blue'))
        self.assertEqual(self.game.scores, {'red':600,'blue':590})
        self.advance(1,BLUE)
        self.assertEqual(self.game.scores, {'red':599,'blue':590})

    def test_unoccupied_controlled_vs_neutral_and_reentry(self):
        self.advance(1,RED)
        self.advance(2)
        self.assertEqual(self.center['red'],3)
        self.advance(10)
        self.assertEqual(self.center['active'],[])
        self.assertEqual(self.center['red'],3)
        self.advance(2,RED)
        self.assertEqual(self.center['owner'],'red')
        self.advance(2)
        self.assertEqual(self.center['red'],5)
        self.advance(4)
        self.assertEqual((self.center['red'],self.center['owner']), (1,'red'))
        self.advance(1)
        self.assertEqual((self.center['red'],self.center['owner']), (0,None))
        self.assertEqual(self.game.scores['blue'],593)
        self.advance(1)
        self.assertEqual(self.game.scores['blue'],593)

    def test_both_teams_hold_different_zones(self):
        self.advance(7, ALL_RED[0], RED, ('blue',2.5,-.8))
        self.assertEqual(self.game.scores, {'red':598,'blue':596})
        self.assertEqual([z['owner'] for z in self.game.zones], ['red','red','blue'])

    def test_zero_ends_immediately_and_freezes(self):
        self.advance(204,*ALL_RED)
        self.assertFalse(self.game.finished)
        self.assertEqual(self.game.scores['blue'],3)
        self.advance(1,*ALL_RED)
        self.assertTrue(self.game.finished)
        self.assertEqual(self.game.winner,'red')
        self.advance(50, BLUE)
        self.assertEqual(self.game.scores, {'red':600,'blue':0})
        self.assertEqual(self.center['owner'],'red')

    def test_time_limit_not_early_stop(self):
        self.advance(299,BLUE)
        self.assertIsNone(self.game.winner)
        self.advance(1,BLUE)
        self.assertEqual(self.game.winner,'blue')
        self.assertFalse(self.game.finished)
        self.advance(10,BLUE)
        self.assertEqual(self.game.scores, {'red':305,'blue':600})
        self.game = League('ul3')
        self.advance(300,RED,BLUE)
        self.assertIsNone(self.game.winner)

    def test_invalid_input_does_not_mutate_score(self):
        for bad in [('green',0.,0.),(False,1.,1.),(0,float('nan'),0.)]:
            with self.assertRaises(ValueError):
                self.game.step([RED,bad])
        for time_s in (-1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                self.game.observe([RED],time_s)
        self.assertEqual(self.center['red'],0)
        self.assertEqual(self.game.scores, {'red':600,'blue':600})

    def test_seat_iterator_matches_positions_across_zones(self):
        self.game.step(ALL_RED, seats=iter([0, 1, 2]))
        self.assertEqual([z['red'] for z in self.game.zones], [1, 1, 1])

    def test_mismatched_seats_preserve_existing_hold(self):
        outside = ('red', 0., -2.4)
        self.game.observe([RED], .1, seats=[2])
        with self.assertRaises(ValueError):
            self.game.observe([outside], .2, seats=[])
        # The rejected sample must not cancel seat 2's two-second hold.
        self.game.step([outside], seats=[2])
        self.assertEqual(self.center['red'], 1)

    def test_brief_entry_at_50_hz_and_exact_expiry(self):
        before = self.center
        # Cross the zone for just one 20 ms sample between score ticks.
        for i in range(1, 123):
            self.game.observe([RED] if i == 21 else [], i/50)
            if i % 50 == 0:
                self.game.step([])
            if i == 121:
                held = self.center
                self.assertEqual(held['active'],['red'])
        self.assertEqual(self.center['active'],[])
        self.assertEqual(before['active'],[])
        self.assertEqual(held['active'],['red'])
        self.game.step([])
        self.assertEqual(self.center['red'],2)

    def test_live_contention_does_not_advance_clock(self):
        self.advance(5,RED)
        for i in range(1,51):
            self.game.observe([RED,BLUE],5+i/50)
        self.assertEqual(self.center['active'],['red','blue'])
        self.assertEqual(self.game.scores, {'red':600,'blue':600})
        self.game.step([RED,BLUE])
        self.assertEqual(self.game.scores, {'red':600,'blue':599})
        self.assertEqual((self.center['red'], self.center['blue']), (5,0))

    def test_unlimited_training_totals_every_zone(self):
        self.game = League("ul3", free=True)
        self.advance(5,*ALL_RED)
        totals = self.game.held_seconds
        self.advance(650,*ALL_RED)
        self.assertEqual(self.game.scores,{})
        self.assertEqual(totals,{'red':0,'blue':0})
        self.assertEqual(self.game.held_seconds,{'red':1950,'blue':0})
        self.advance(13,BLUE)
        self.assertEqual(self.center['owner'],'blue')
        self.assertEqual(self.game.held_seconds,{'red':1971,'blue':1})
        self.assertFalse(self.game.finished)
        self.assertIsNone(self.game.winner)
        for field in ('ul1','uc'):
            game = League(field, free=True)
            game.observe([RED],.2)
            game.step([RED])
            self.assertEqual((game.zones,game.scores,game.held_seconds),([],{},{}))


if __name__ == '__main__':
    unittest.main()
