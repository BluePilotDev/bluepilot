"""BluePilot: the UI simulation's replay, scenarios and stats helpers."""
import unittest

import numpy as np
from openpilot.cereal import log, messaging

from openpilot.bluepilot.tools.ui_sim.replay import wanted
from openpilot.bluepilot.tools.ui_sim.scenarios import (BY_NAME, GAP, LANE_W, LC_WAIT, SCENARIOS, AlertSize, LCD, LCS,
                                                        MADSState, OPState, Player, pick)
from openpilot.bluepilot.tools.ui_sim.ui_stats import summary

SERVICES = ('modelV2', 'carState', 'selfdriveState', 'selfdriveStateSP', 'carControl', 'radarState', 'longitudinalPlan',
            'longitudinalPlanSP', 'controlsState', 'onroadEvents')
XS = np.linspace(0.0, 192.0, 33).tolist()


def message(name: str):
  if name == 'onroadEvents':
    return messaging.new_message(name, 0)
  b = messaging.new_message(name)
  if name == 'modelV2':  # a straight road, four lines, the car centered in its lane
    m = b.modelV2
    m.position.x, m.position.y = XS, [0.0] * len(XS)
    m.velocity.x, m.orientationRate.z = [25.0] * len(XS), [0.0] * len(XS)
    for ln, y in zip(m.init('laneLines', 4), (-5.4, -1.8, 1.8, 5.4), strict=True):
      ln.x, ln.y = XS, [y] * len(XS)
    for ln, y in zip(m.init('roadEdges', 2), (-7.4, 7.4), strict=True):
      ln.x, ln.y = XS, [y] * len(XS)
    m.laneLineProbs, m.laneLineStds = [0.7, 0.9, 0.9, 0.7], [0.3] * 4
  return b


def edited(name: str, scenario: str, t: float, **player_args):
  """Message name as the scenario leaves it t s in, and the messages it sends with it."""
  player = Player(pick(scenario), **player_args)
  b = message(name)
  extra = player.edit(name, b, GAP + t)  # t s into the scenario, played alone
  return getattr(b, name), extra


class TestWanted(unittest.TestCase):
  def test_sends_what_the_onroad_ui_reads(self):
    for name in ('modelV2', 'carState', 'deviceState', 'pandaStates', 'selfdriveState', 'radarState'):
      self.assertTrue(wanted(name), name)

  def test_never_sends_what_the_ui_publishes(self):
    # a second publisher of these crashes the UI
    for name in ('uiDebug', 'userBookmark', 'bookmarkButton'):
      self.assertFalse(wanted(name), name)

  def test_skips_heavy_and_unknown_services(self):
    for name in ('can', 'sendcan', 'roadEncodeIdx', 'not_a_service'):
      self.assertFalse(wanted(name), name)


class TestPick(unittest.TestCase):
  def test_all_and_none(self):
    self.assertEqual(pick('all'), SCENARIOS)
    self.assertEqual(pick('none'), [])

  def test_by_name_in_the_order_given(self):
    self.assertEqual([s.name for s in pick('follow, cut_in')], ['follow', 'cut_in'])

  def test_an_unknown_name_says_which(self):
    with self.assertRaisesRegex(ValueError, 'nope'):
      pick('follow,nope')


class TestPlayer(unittest.TestCase):
  def test_a_gap_before_each_scenario_then_it_loops(self):
    player = Player(pick('follow,cut_in'))
    follow, cut_in = BY_NAME['follow'], BY_NAME['cut_in']
    self.assertIsNone(player.current(GAP - 0.1)[0])
    self.assertEqual(player.current(GAP + 1.0), (follow, 1.0))
    self.assertIsNone(player.current(GAP + follow.duration + 0.1)[0])
    self.assertEqual(player.current(2 * GAP + follow.duration + 0.5)[0], cut_in)
    self.assertEqual(player.current(player.cycle + GAP + 1.0)[0], follow)

  def test_no_scenarios_leaves_the_drive_alone_but_engaged(self):
    player = Player([])
    b = message('selfdriveState')
    self.assertEqual(player.edit('selfdriveState', b, 10.0), [])
    self.assertTrue(b.selfdriveState.enabled)

  def test_engaged_throughout_unless_as_logged(self):
    ss, _ = edited('selfdriveState', 'follow', 1.0)
    self.assertTrue(ss.enabled)
    self.assertEqual(ss.state, OPState.enabled)
    ss, _ = edited('selfdriveState', 'follow', 1.0, engaged=False)
    self.assertFalse(ss.enabled)

  def test_names_the_scenario_only_when_no_alert_is_up(self):
    ss, _ = edited('selfdriveState', 'follow', 1.0)
    self.assertEqual(ss.alertText1, 'Sim: following a lead')
    self.assertEqual(ss.alertSize, AlertSize.small)
    ss, _ = edited('selfdriveState', 'hard_brake', 4.0)
    self.assertEqual(ss.alertText1, 'BRAKE!')
    ss, _ = edited('selfdriveState', 'follow', 1.0, label=False)
    self.assertEqual(ss.alertSize, AlertSize.none)

  def test_clears_events_when_the_scenario_changes(self):
    player = Player(pick('gas_override'))
    extra = player.edit('carState', message('carState'), GAP + 0.5)
    self.assertEqual([(n, len(m.onroadEvents)) for n, m in extra], [('onroadEvents', 0)])
    self.assertEqual(player.edit('carState', message('carState'), GAP + 0.6), [])

  def test_every_scenario_edits_every_message(self):
    # every field a scenario sets exists and takes its value, at every moment of it
    for s in SCENARIOS:
      player = Player([s])
      for t in np.arange(0.0, s.duration, 0.25):
        for name in SERVICES:
          b = message(name)
          for _, m in player.edit(name, b, GAP + t):
            m.to_bytes()
          b.to_bytes()


class TestScenarios(unittest.TestCase):
  def test_lane_change_moves_the_lines_and_plans_into_the_new_lane(self):
    halfway = 1.0 + LC_WAIT + 1.5  # s in: half way across
    m, _ = edited('modelV2', 'lane_change_right', halfway)
    self.assertEqual((m.meta.laneChangeState, m.meta.laneChangeDirection), (LCS.laneChangeStarting, LCD.right))
    self.assertAlmostEqual(m.laneLines[1].y[0], -1.8 - LANE_W / 2, places=3)  # moved right: the lines move left
    self.assertAlmostEqual(m.position.y[0], 0.0, places=3)  # the path starts at the car
    self.assertAlmostEqual(m.position.y[-1], LANE_W / 2, places=3)  # and ends in the new lane's center
    m, _ = edited('modelV2', 'lane_change_left', halfway)
    self.assertAlmostEqual(m.position.y[-1], -LANE_W / 2, places=3)

  def test_lane_change_waits_with_the_blinker_on(self):
    cs, _ = edited('carState', 'lane_change_left', 1.5)
    self.assertTrue(cs.leftBlinker)
    self.assertFalse(cs.rightBlinker)
    m, _ = edited('modelV2', 'lane_change_left', 1.5)
    self.assertEqual(m.meta.laneChangeState, LCS.preLaneChange)

  def test_blocked_lane_change_has_a_car_in_the_blind_spot(self):
    cs, _ = edited('carState', 'lane_change_blocked', 3.0)
    self.assertTrue(cs.leftBlinker and cs.leftBlindspot)
    ss, _ = edited('selfdriveState', 'lane_change_blocked', 3.0)
    self.assertEqual(ss.alertType, 'laneChangeBlocked/warning')

  def test_hard_brake_closes_the_gap_and_warns(self):
    far, _ = edited('radarState', 'hard_brake', 0.5)
    near, _ = edited('radarState', 'hard_brake', 4.5)
    self.assertTrue(near.leadOne.present and near.leadOne.radar)
    self.assertLess(near.leadOne.dRel, far.leadOne.dRel)
    self.assertLess(near.leadOne.vRel, 0.0)
    ss, _ = edited('selfdriveState', 'hard_brake', 4.0)
    self.assertEqual(ss.alertType, 'fcw/permanent')

  def test_cut_in_crosses_into_the_lane(self):
    beside, _ = edited('radarState', 'cut_in', 1.0)
    self.assertFalse(beside.leadOne.present)
    self.assertAlmostEqual(beside.leadTwo.yRel, LANE_W, places=3)
    merged, _ = edited('radarState', 'cut_in', 5.5)
    self.assertTrue(merged.leadOne.present)
    self.assertAlmostEqual(merged.leadOne.yRel, 0.0, places=3)

  def test_stop_and_go_stops_then_moves_off(self):
    stopped, _ = edited('carState', 'stop_and_go', 8.0)
    self.assertEqual(stopped.vEgo, 0.0)
    self.assertTrue(stopped.standstill)
    moving, _ = edited('carState', 'stop_and_go', 16.0)
    self.assertGreater(moving.vEgo, 5.0)

  def test_curves_bend_the_road(self):
    m, _ = edited('modelV2', 'curves', 3.0)  # the right half of the S, at its tightest
    self.assertGreater(m.laneLines[1].y[-1] - m.laneLines[1].y[0], 50.0)
    self.assertGreater(m.orientationRate.z[0], 0.0)

  def test_gas_override_overrides_speed_control(self):
    ss, _ = edited('selfdriveState', 'gas_override', 2.0)
    self.assertEqual(ss.state, OPState.overriding)
    _, extra = edited('modelV2', 'gas_override', 2.0)
    events = [m.onroadEvents[0] for n, m in extra if n == 'onroadEvents' and len(m.onroadEvents)]
    self.assertTrue(events and events[0].overrideLongitudinal)
    self.assertEqual(events[0].name, log.OnroadEvent.EventName.gasPressedOverride)

  def test_steer_override_pauses_steering(self):
    sp, _ = edited('selfdriveStateSP', 'steer_override', 2.0)
    self.assertEqual(sp.mads.state, MADSState.overriding)

  def test_disengage_then_engaged_again(self):
    ss, _ = edited('selfdriveState', 'disengage', 3.0)
    self.assertFalse(ss.enabled)
    cc, _ = edited('carControl', 'disengage', 3.0)
    self.assertFalse(cc.latActive or cc.longActive)
    ss, _ = edited('selfdriveState', 'disengage', 7.0)
    self.assertTrue(ss.enabled)

  def test_distraction_alerts_escalate(self):
    types = [edited('selfdriveState', 'distracted', t)[0].alertType for t in (2.0, 5.0, 8.0)]
    self.assertEqual(types, ['driverDistracted1/permanent', 'driverDistracted2/permanent',
                             'driverDistracted3/permanent'])

  def test_take_control_is_full_screen(self):
    ss, _ = edited('selfdriveState', 'take_control', 2.0)
    self.assertEqual((ss.alertText1, ss.alertSize), ('TAKE CONTROL IMMEDIATELY', AlertSize.full))

  def test_faded_lines_lose_their_probability(self):
    m, _ = edited('modelV2', 'faded_lines', 4.0)
    self.assertLess(max(m.laneLineProbs), 0.1)


class TestSummary(unittest.TestCase):
  def test_fps_from_the_frame_count(self):
    self.assertTrue(summary([40.0] * 600, [50.0] * 600, 30.0).startswith('20.0 fps'))

  def test_no_frames_says_so(self):
    self.assertIn('is the UI running', summary([], [], 10.0))


if __name__ == '__main__':
  unittest.main()
