"""Limits without a +/- press (bp_speed_limit_no_confirm.py): with the setting on a new limit becomes the set speed at
once and the cluster is walked to it, the driver's own press holds until the next limit, and with the setting off, or
on a car where ICBM does not move a Ford's set speed, Speed Limit Assist is as before. With the second setting a
change of that size or more is asked about first and a smaller one is taken. Every drive and every state here runs
twice: under openpilot longitudinal, and on Ford's own ACC (the FordAcc classes)."""
import itertools
import json
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np

from opendbc.car.ford.values import CAR as FORD
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, VCruiseHelper
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import speed_limit_assist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import ACTIVE_STATES, SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

from openpilot.bluepilot.selfdrive.car import bp_speed_limit_no_confirm as no_confirm
from openpilot.bluepilot.selfdrive.car.tests.test_bp_icbm_op_long import ButtonType, Drive, SETTINGS_UI, SlaState, setup_car

EXPEDITION = FORD.FORD_EXPEDITION_MK4


def turn_on(on=True, confirm=None) -> None:
  """confirm: a change of that many mph (km/h) or more is still asked about."""
  Params().put_bool(no_confirm.PARAM, on, block=True)
  if confirm is not None:
    Params().put(no_confirm.CONFIRM_PARAM, confirm, block=True)


class TestLimitToCluster(OpenpilotTestCase):
  """card, plannerd and selfdrived together, against a PCM that moves 1 mph for each press (Drive)."""
  OP_LONG = True

  def drive(self, engage_mph, on=True, confirm=None, **setup):
    turn_on(on, confirm)
    return Drive(engage_mph, **{"op_long": self.OP_LONG, **setup})

  def test_each_limit_is_taken_without_a_press_and_the_cluster_follows_up_and_down(self):
    drive = self.drive(30)
    for limit_mph in (45, 65, 25, 35, 70):
      with self.subTest(limit_mph=limit_mph):
        drive.limit_mph = limit_mph
        drive.frames(1200)
        self.assertTrue(drive.sla.state in ACTIVE_STATES)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (limit_mph, limit_mph))

  def test_no_prompt_is_ever_shown(self):
    drive = self.drive(60)
    drive.limit_mph = 45
    for _ in range(300):
      drive.step()
      self.assertNotEqual(drive.sla.state, SlaState.preActive)

  def test_off_by_default_and_off_still_asks(self):
    self.assertFalse(Params().get(no_confirm.PARAM, return_default=True))
    drive = self.drive(60, on=False)
    drive.limit_mph = 45
    drive.frames(300)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (60, 60, 0))

  def test_with_icbm_off_the_setting_does_nothing(self):
    drive = self.drive(45, icbm=False)
    self.assertIsNone(drive.sla.bp_no_confirm)
    drive.limit_mph = 35
    drive.frames(300)
    # under openpilot longitudinal Speed Limit Assist asks; on Ford's own ACC without ICBM it is not offered at all
    self.assertEqual(drive.sla.state, SlaState.preActive if self.OP_LONG else SlaState.disabled)
    self.assertEqual((drive.pcm_mph, drive.presses), (45, 0))

  def test_a_driver_press_holds_until_the_next_limit(self):
    for button, held_mph in ((ButtonType.accelCruise, 46), (ButtonType.decelCruise, 44)):
      with self.subTest(held_mph=held_mph):
        drive = self.drive(60)
        drive.limit_mph = 45
        drive.frames(600)
        drive.tap(button)
        drive.frames(2000)
        self.assertEqual(drive.sla.state, SlaState.inactive)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (held_mph, held_mph))
        drive.limit_mph = 55
        drive.frames(600)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (55, 55))

  def test_a_driver_press_while_the_cluster_is_being_walked_stops_it_there(self):
    drive = self.drive(60)
    drive.limit_mph = 35
    while drive.pcm_mph > 50:
      drive.step()
    drive.tap(ButtonType.accelCruise)
    drive.frames(2000)
    self.assertEqual(drive.sla.state, SlaState.inactive)
    self.assertEqual(drive.target_mph, drive.pcm_mph)
    self.assertTrue(48 <= drive.pcm_mph <= 52, drive.pcm_mph)

  def test_a_limit_that_goes_away_leaves_the_drivers_set_speed(self):
    drive = self.drive(60)
    drive.limit_mph = 45
    drive.frames(600)
    drive.tap(ButtonType.accelCruise)
    drive.frames(200)
    drive.limit_mph = 0
    drive.frames(1000)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (46, 46))

  def test_turned_on_and_off_during_a_drive(self):
    drive = self.drive(60, on=False)
    drive.limit_mph = 45
    drive.frames(200)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    turn_on()                                     # with the prompt showing: the limit is taken
    drive.frames(1200)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))
    turn_on(False)
    drive.frames(400)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))
    drive.limit_mph = 35                          # and the next one is asked about again
    drive.frames(300)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))

  def test_a_limit_that_arrives_during_a_press_is_not_lost(self):
    # the target follows the cluster through a press and 0.2 s after it, over whatever Speed Limit Assist writes
    for limit_mph in (35, 65):
      for held_frames in (12, 40):
        for offset in range(0, 60, 4):   # the limit from the press on, at every phase of the 20 Hz planner
          with self.subTest(limit_mph=limit_mph, held_frames=held_frames, offset=offset):
            drive = self.drive(46)
            for i in range(61):
              if i == offset:
                drive.limit_mph = limit_mph
              if i == 3:                 # the PCM takes the tap
                drive.pcm_mph += 1
              drive.step(*[(ButtonType.accelCruise, i == 0)] if i in (0, held_frames) else [])
            drive.frames(450)
            # the limit, or the driver's own speed: never a set speed that says one and a target that says the other
            self.assertEqual(drive.target_mph, drive.pcm_mph)
            self.assertEqual(drive.target_mph, limit_mph if drive.sla.state in ACTIVE_STATES else 47)
            if offset > held_frames:     # the button was let go: the limit is the newer wish
              self.assertEqual(drive.target_mph, limit_mph)

  def test_a_long_hold_over_a_new_limit_is_the_drivers(self):
    drive = self.drive(46)
    drive.step((ButtonType.accelCruise, True))
    drive.frames(20)
    drive.limit_mph = 65
    drive.frames(300)
    drive.pcm_mph = 50
    drive.step((ButtonType.accelCruise, False))
    drive.frames(1000)
    self.assertEqual((drive.sla.state, drive.target_mph, drive.pcm_mph), (SlaState.inactive, 50, 50))

  def test_a_brake_and_a_resume_keep_the_drivers_set_speed(self):
    drive = self.drive(60)
    drive.limit_mph = 65
    drive.frames(600)
    for _ in range(5):
      drive.tap(ButtonType.decelCruise)
      drive.frames(60)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (60, 60))
    drive.enabled = False
    drive.frames(500)
    drive.enabled = True
    drive.frames(1000)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (60, 60))
    drive.limit_mph = 45
    drive.frames(1000)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))

  def test_a_set_speed_chosen_in_a_short_gap_holds_when_the_same_limit_returns(self):
    # the limit goes away, cruise is canceled and resumed with no limit posted, and the driver lowers the set speed
    drive = self.drive(65)
    drive.limit_mph = 65
    drive.frames(300)
    drive.limit_mph = 0
    drive.enabled = False
    drive.frames(300)
    drive.enabled = True
    drive.frames(200)
    for _ in range(5):
      drive.tap(ButtonType.decelCruise)
      drive.frames(65)
    drive.limit_mph = 65                          # 12 s after it went: the same limit, not a new one
    drive.frames(700)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.sla.state), (60, 60, SlaState.inactive))
    drive.limit_mph = 55                          # another one is taken
    drive.frames(700)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (55, 55))

  def test_taps_right_after_a_resume_hold(self):
    for first in (20, 30, 40):          # frames from the engage to the first tap
      for between in (12, 22, 32):
        with self.subTest(first=first, between=between):
          drive = self.drive(45)
          drive.enabled = False
          drive.limit_mph = 65
          drive.frames(100)
          drive.enabled = True
          drive.frames(first)
          for _ in range(5):
            drive.tap(ButtonType.decelCruise)
            drive.frames(between)
          drive.frames(550)
          self.assertEqual((drive.target_mph, drive.pcm_mph), (40, 40))

  def test_a_higher_limit_on_the_sample_of_a_press_is_not_taken(self):
    # with no limit before, with one the driver has left, and with one only just written
    for before, frames, taps, held in ((0, 200, 0, 44), (45, 200, 1, 43), (45, 5, 0, 44)):
      with self.subTest(before=before, frames=frames):
        drive = self.drive(45)
        drive.limit_mph = before
        drive.frames(frames)
        for _ in range(taps):
          drive.tap(ButtonType.decelCruise)
          drive.frames(60)
        while drive.frame % 5:
          drive.step()
        drive.step((ButtonType.decelCruise, True))
        drive.frames(3)
        drive.pcm_mph -= 1
        drive.step()
        drive.limit_mph = 65
        drive.frames(8)
        drive.step((ButtonType.decelCruise, False))
        drive.frames(600)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (held, held))

  def test_a_big_change_is_asked_about_and_a_small_one_is_taken(self):
    drive = self.drive(60, confirm=20)
    drive.limit_mph = 45                             # 15 mph: taken
    drive.frames(1200)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))
    drive.limit_mph = 70                             # 25 mph: asked about, and nothing moves before the answer
    drive.frames(300)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    self.assertTrue(drive.sla.is_enabled)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (45, 45))
    drive.presses = 0
    drive.tap(ButtonType.accelCruise)
    drive.frames(5)                                  # the planner's next sample
    for _ in range(1500):                            # one press: it is not asked about a second time on its way there
      drive.step()
      self.assertNotEqual(drive.sla.state, SlaState.preActive)
    self.assertTrue(drive.sla.state in ACTIVE_STATES)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (70, 70))

  def test_at_the_lowest_position_every_change_is_asked_about(self):
    drive = self.drive(60, confirm=no_confirm.CONFIRM_MIN)
    for limit_mph, button in ((55, ButtonType.decelCruise), (60, ButtonType.accelCruise), (35, ButtonType.decelCruise)):
      with self.subTest(limit_mph=limit_mph):
        before = drive.pcm_mph
        drive.limit_mph = limit_mph
        drive.frames(200)
        self.assertEqual(drive.sla.state, SlaState.preActive)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (before, before))
        drive.tap(button)
        drive.frames(1500)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (limit_mph, limit_mph))

  def test_at_the_highest_position_nothing_is_asked(self):
    self.assertEqual(Params().get(no_confirm.CONFIRM_PARAM, return_default=True), no_confirm.CONFIRM_NEVER)
    drive = self.drive(85, confirm=no_confirm.CONFIRM_NEVER)
    drive.limit_mph = 25
    for _ in range(4000):
      drive.step()
      self.assertNotEqual(drive.sla.state, SlaState.preActive)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (25, 25))

  def test_a_prompt_left_unanswered_holds_the_drivers_set_speed(self):
    drive = self.drive(70, confirm=10)
    drive.limit_mph = 55
    drive.frames(int(no_confirm.ASK_TIME * 100) - 50)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    drive.frames(200)
    self.assertEqual(drive.sla.state, SlaState.inactive)
    drive.limit_mph = 0                              # the same limit back after a short gap is not asked about again
    drive.frames(300)
    drive.limit_mph = 55
    for _ in range(600):
      drive.step()
      self.assertEqual(drive.sla.state, SlaState.inactive)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (70, 70, 0))
    drive.limit_mph = 65                             # another limit, a small change: taken
    drive.frames(1000)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (65, 65))

  def test_a_press_away_from_the_limit_asked_about_declines_it(self):
    drive = self.drive(70, confirm=10)
    drive.limit_mph = 55
    drive.frames(200)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    drive.tap(ButtonType.accelCruise)
    drive.frames(40)
    self.assertEqual(drive.sla.state, SlaState.inactive)   # at once, not when the prompt runs out
    drive.frames(1500)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (71, 71))

  def test_a_press_from_before_the_prompt_does_not_answer_it(self):
    drive = self.drive(70, confirm=10)
    drive.tap(ButtonType.decelCruise)                # the driver's own Set-, and 100 ms later a much lower limit
    drive.frames(10)
    drive.presses = 0
    drive.limit_mph = 45
    drive.frames(200)
    self.assertEqual(drive.sla.state, SlaState.preActive)
    self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (69, 69, 0))

  def test_a_button_let_go_as_the_prompt_comes_up_does_not_answer_it(self):
    for held_frames in (55, 60, 75):                 # Resume held through the engage: its release counts as a Set+
      with self.subTest(held_frames=held_frames):
        drive = self.drive(45, confirm=10)
        drive.enabled = False
        drive.limit_mph = 70
        drive.frames(200)
        drive.step((ButtonType.resumeCruise, True))
        drive.frames(4)
        drive.enabled = True
        drive.frames(held_frames)
        drive.step((ButtonType.resumeCruise, False))
        drive.frames(1000)
        self.assertEqual((drive.target_mph, drive.pcm_mph, drive.presses), (45, 45, 0))

    drive = self.drive(45, confirm=10)               # a Set+ tap for one limit, and a still higher one right after it
    drive.toggle_late = True
    drive.limit_mph = 60
    drive.frames(100)
    drive.tap(ButtonType.accelCruise)
    drive.limit_mph = 80
    drive.frames(1000)
    self.assertNotEqual(drive.target_mph, 80)
    self.assertEqual(drive.target_mph, drive.pcm_mph)

    drive = self.drive(45, confirm=10)               # the driver's own Set+, its release still on its way to the planner
    drive.tap(ButtonType.accelCruise)
    while drive.frame % 5:
      drive.step()
    drive.limit_mph = 65
    drive.frames(1000)
    self.assertEqual((drive.target_mph, drive.pcm_mph), (46, 46))

  def test_a_press_away_as_the_limit_asked_about_changes_or_goes(self):
    for then_mph, gap in ((50, 0), (0, 90)):         # a higher limit on the sample of the Set-; the limit gone on it
      with self.subTest(then_mph=then_mph):
        drive = self.drive(45, confirm=10)
        drive.limit_mph = 65
        drive.frames(200)
        self.assertEqual(drive.sla.state, SlaState.preActive)
        drive.step((ButtonType.decelCruise, True))
        drive.frames(3)
        drive.pcm_mph -= 1
        drive.step()
        drive.limit_mph = then_mph
        drive.frames(8)
        drive.step((ButtonType.decelCruise, False))
        drive.frames(gap)
        drive.limit_mph = then_mph or 65
        for _ in range(600):
          drive.step()
          self.assertNotEqual(drive.sla.state, SlaState.preActive)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (44, 44))

  def test_a_limit_written_again_after_a_press_is_asked_about_if_it_is_now_far(self):
    for engage_mph, button, held_mph in ((46, ButtonType.decelCruise, 45), (64, ButtonType.accelCruise, 65)):
      with self.subTest(engage_mph=engage_mph):
        drive = self.drive(engage_mph, confirm=10)
        drive.limit_mph = 55                         # 9 mph: taken, and on the same moment the driver's press makes it 10
        drive.tap(button)
        asked = False
        for _ in range(1000):
          drive.step()
          asked = asked or drive.sla.state == SlaState.preActive
        self.assertTrue(asked)
        self.assertEqual((drive.target_mph, drive.pcm_mph), (held_mph, held_mph))

  def test_an_answer_to_one_limit_is_not_an_answer_to_the_next(self):
    drive = self.drive(45, confirm=10)
    drive.limit_mph = 70
    drive.frames(200)
    drive.tap(ButtonType.accelCruise)                # confirmed, and the cluster is on its way to 70
    drive.frames(60)
    while drive.frame % 5:
      drive.step()
    drive.limit_mph = 75                             # 5 mph more: taken, and lost to the driver's Set- at that moment
    drive.tap(ButtonType.decelCruise)
    held_mph = drive.pcm_mph
    asked = False
    for _ in range(1000):
      drive.step()
      asked = asked or drive.sla.state == SlaState.preActive
    self.assertTrue(asked)                           # from there 75 is far: asked about, not written again unasked
    self.assertEqual((drive.target_mph, drive.pcm_mph), (held_mph, held_mph))

  def test_disengaged_nothing_moves(self):
    drive = self.drive(60)
    drive.enabled = False
    drive.limit_mph = 45
    drive.frames(300)
    self.assertEqual(drive.sla.state, SlaState.disabled)
    self.assertEqual((drive.pcm_mph, drive.presses), (60, 0))


class TestStates(OpenpilotTestCase):
  """Speed Limit Assist alone, one planner sample at a time, with the limit posted now and the one kept from before."""

  OP_LONG = True

  def sla(self, on=True, car_name=EXPEDITION, op_long=None, icbm=True, metric=False, confirm=None):
    turn_on(on, confirm)
    CI, params = setup_car(car_name, op_long=self.OP_LONG if op_long is None else op_long, icbm=icbm)
    params.put_bool("IsMetric", metric, block=True)
    return SpeedLimitAssist(CI.CP, CI.CP_SP)

  @staticmethod
  def sample(sla, posted_mph, set_mph, kept_mph=None, n=1, engaged=True):
    kept_mph = posted_mph if kept_mph is None else kept_mph
    for _ in range(n):
      sla.update(engaged, False, set_mph * CV.MPH_TO_MS, 0., set_mph * CV.MPH_TO_MS, posted_mph * CV.MPH_TO_MS,
                 kept_mph * CV.MPH_TO_MS, kept_mph > 0, 0., EventsSP())
    return sla.state

  ANSWERABLE = int(no_confirm.ANSWER_AFTER / speed_limit_assist.DT_MDL) + 1   # samples after which a release is an answer

  def asked_about(self, limit_mph, set_mph, confirm, shown=0):
    """Active at the set speed, then a limit far enough from it to be asked about, the prompt up for that many samples."""
    sla = self.active_at(set_mph, confirm=confirm)
    self.assertEqual(self.sample(sla, limit_mph, set_mph, n=1 + shown), SlaState.preActive)
    return sla

  def assert_stays_inactive(self, one_sample, n=100):
    """On every sample: a limit taken for a moment and dropped again would have moved the set speed on the road."""
    self.assertEqual({one_sample() for _ in range(n)}, {SlaState.inactive})

  def active_at(self, mph, **setup):
    sla = self.sla(**setup)
    self.assertTrue(self.sample(sla, mph, mph, n=40) in ACTIVE_STATES)
    return sla

  def held_with_no_limit_posted(self, limit_mph, set_mph):
    sla = self.active_at(limit_mph)
    self.assertEqual(self.sample(sla, limit_mph, set_mph, n=40), SlaState.inactive)
    self.assert_stays_inactive(lambda: self.sample(sla, 0, set_mph, kept_mph=limit_mph))
    return sla

  def test_the_half_second_after_an_engage(self):
    sla = self.sla()
    self.assertEqual(self.sample(sla, 45, 60, n=10), SlaState.disabled)
    self.assertTrue(self.sample(sla, 45, 60, n=2) in ACTIVE_STATES)
    sla = self.sla()
    self.sample(sla, 45, 60, n=8)
    self.assertEqual(self.sample(sla, 45, 61, n=10), SlaState.disabled)  # the car's set speed showing late starts it again
    self.assertTrue(self.sample(sla, 45, 61, n=2) in ACTIVE_STATES)

    sla = self.active_at(45)                                             # and at a second engage
    self.sample(sla, 45, 45, engaged=False)
    self.sample(sla, 45, 60, n=3)
    self.assertEqual(self.sample(sla, 45, 61, n=10), SlaState.disabled)
    self.assertTrue(self.sample(sla, 45, 61, n=2) in ACTIVE_STATES)

  def test_turned_on_after_the_prompt_ran_out(self):
    sla = self.sla(on=False)
    while self.sample(sla, 45, 60) != SlaState.preActive:
      pass
    while self.sample(sla, 45, 60) != SlaState.inactive:
      pass
    turn_on(True)
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 60))         # it is read every 3 s; that limit was left unconfirmed
    self.assertTrue(sla.bp_no_confirm.on)
    self.assertTrue(self.sample(sla, 55, 60) in ACTIVE_STATES)

  def test_a_limit_kept_from_an_earlier_road_is_not_taken_at_an_engage(self):
    sla = self.sla()
    self.sample(sla, 0, 30, kept_mph=65, n=11)                           # the half second after the engage
    self.assert_stays_inactive(lambda: self.sample(sla, 0, 30, kept_mph=65))
    self.assertTrue(self.sample(sla, 65, 30) in ACTIVE_STATES)           # posted again, it is

  def test_with_no_limit_the_set_speed_is_the_drivers(self):
    self.assertEqual(self.sample(self.sla(), 0, 40, n=100), SlaState.inactive)

  def test_a_new_limit_on_the_sample_its_last_write_shows_is_taken(self):
    sla = self.sla()
    while self.sample(sla, 66, 50) not in ACTIVE_STATES:
      pass
    self.assertTrue(self.sample(sla, 44, 66) in ACTIVE_STATES)
    self.assertTrue(self.sample(sla, 44, 44, n=40) in ACTIVE_STATES)
    self.assertEqual(round(sla.output_v_target * CV.MS_TO_MPH), 44)
    sla = self.sla()
    while self.sample(sla, 55, 40) not in ACTIVE_STATES:
      pass
    self.assertTrue(self.sample(sla, 70, 55) in ACTIVE_STATES)           # a higher one too

  def test_a_press_and_a_new_limit_on_one_sample(self):
    self.assertEqual(self.sample(self.active_at(44), 71, 43), SlaState.inactive)        # a higher one does not override it
    self.assertTrue(self.sample(self.active_at(80), 55, 79) in ACTIVE_STATES)           # a lower one is taken
    self.assertTrue(self.sample(self.held_with_no_limit_posted(50, 54), 40, 53) in ACTIVE_STATES)

  def test_a_limit_going_away_is_not_a_new_one(self):
    for set_mph in (40, 70):
      with self.subTest(set_mph=set_mph):
        sla = self.held_with_no_limit_posted(55, set_mph)
        self.assertTrue(self.sample(sla, 45, set_mph) in ACTIVE_STATES)
    self.assertEqual(self.sample(self.active_at(55), 0, 60, kept_mph=55), SlaState.inactive)  # a press as it goes away holds
    self.assertTrue(self.sample(self.active_at(55), 0, 55, kept_mph=55, n=100) in ACTIVE_STATES)  # with no press it stays

  def test_the_same_limit_after_a_gap(self):
    sla = self.held_with_no_limit_posted(50, 54)                      # a short gap in the data: still the driver's
    self.assert_stays_inactive(lambda: self.sample(sla, 50, 54))
    sla = self.held_with_no_limit_posted(50, 54)                      # after a minute with none it is a new one
    self.sample(sla, 0, 54, kept_mph=50, n=1200)
    self.assertTrue(self.sample(sla, 50, 54) in ACTIVE_STATES)
    sla = self.held_with_no_limit_posted(50, 54)                      # another limit in between, too
    self.assertTrue(self.sample(sla, 40, 54) in ACTIVE_STATES)
    self.assertEqual(self.sample(sla, 40, 40, n=20), SlaState.active)
    self.assertTrue(self.sample(sla, 50, 40) in ACTIVE_STATES)
    sla = self.held_with_no_limit_posted(50, 54)                      # also when it comes back with cruise off
    self.sample(sla, 40, 54, engaged=False)
    self.sample(sla, 50, 54, engaged=False)
    self.assertTrue(self.sample(sla, 50, 54, n=12) in ACTIVE_STATES)

  def posted_then_gone(self, limit_mph, set_mph, gap=40):
    """Cruise engaged with no limit posted, a while after one was. The setting is read on the second sample."""
    sla = self.sla()
    self.sample(sla, limit_mph, set_mph, n=3, engaged=False)
    self.assertEqual(sla.bp_no_confirm.last_limit, limit_mph * CV.MPH_TO_MS)
    self.assertEqual(self.sample(sla, 0, set_mph, kept_mph=limit_mph, n=gap), SlaState.inactive)
    return sla

  def test_a_press_with_no_limit_taken_is_a_press_away_from_the_last_one_posted(self):
    sla = self.posted_then_gone(65, 65)                               # in a short gap in the data
    self.assertEqual(self.sample(sla, 0, 60, kept_mph=65, n=40), SlaState.inactive)
    self.assert_stays_inactive(lambda: self.sample(sla, 65, 60))
    self.assertTrue(self.sample(sla, 55, 60) in ACTIVE_STATES)        # another limit is taken
    sla = self.posted_then_gone(65, 65)                               # with no press the limit is taken when it returns
    self.assertTrue(self.sample(sla, 65, 65) in ACTIVE_STATES)
    sla = self.posted_then_gone(65, 65, gap=1300)                     # after a minute with none it is a new limit,
    self.assertEqual(self.sample(sla, 0, 60, kept_mph=65), SlaState.inactive)  # also with the press on the sample before
    self.assertTrue(self.sample(sla, 65, 60) in ACTIVE_STATES)
    sla = self.sla()                                                  # with no limit posted before, the first one is taken
    self.sample(sla, 0, 65, kept_mph=0, n=40)
    self.assertEqual(self.sample(sla, 0, 60, kept_mph=0, n=40), SlaState.inactive)
    self.assertTrue(self.sample(sla, 65, 60) in ACTIVE_STATES)

  def test_a_press_at_a_limit_left_unconfirmed_holds_against_it(self):
    sla = self.sla(on=False)
    while self.sample(sla, 45, 60) != SlaState.preActive:
      pass
    while self.sample(sla, 45, 60) != SlaState.inactive:
      pass
    turn_on(True)
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 60))         # read by now; the limit stays untaken
    self.assertEqual(self.sample(sla, 45, 58), SlaState.inactive)        # the driver's press
    self.sample(sla, 0, 58, kept_mph=45, n=40)
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 58))         # back after a short gap: not a new limit

  def test_a_set_speed_brought_to_the_limit_by_hand_takes_nothing(self):
    # 75 mph plus 10%, as the plan's 32-bit float: it is stored and shown as 83, and rounds to 82 itself
    final = float(np.float32(82.5 * CV.MPH_TO_MS)) * CV.MS_TO_MPH
    sla = self.sla()
    self.assertTrue(self.sample(sla, 75, 83, kept_mph=final, n=40) in ACTIVE_STATES)
    for set_mph in (82, 83, 82):
      self.assertEqual(self.sample(sla, 75, set_mph, kept_mph=final, n=100), SlaState.inactive)

  def test_what_the_state_machine_expects_is_what_the_cruise_helper_writes(self):
    for metric in (False, True):
      sla = self.sla(metric=metric)
      helper = VCruiseHelper(sla.CP, sla.CP_SP)
      helper.get_minimum_set_speed(metric)
      for limit_kph in (*np.arange(5., 160., 0.37), *np.arange(5.05, 160., 0.1), 99.44999821472169):
        helper.has_speed_limit = True
        helper.sla_state, helper.prev_sla_state = SlaState.active, SlaState.inactive
        # the planner has the limit as a 64-bit float; the helper reads it from the plan, a 32-bit one
        sla._speed_limit_final_last = float(limit_kph) * CV.KPH_TO_MS
        helper.speed_limit_final_last_kph = float(np.float32(sla._speed_limit_final_last)) * CV.MS_TO_KPH
        helper.update_speed_limit_assist_v_cruise_non_pcm()
        self.assertAlmostEqual(sla.bp_no_confirm.written_kph(sla), float(helper.v_cruise_kph), msg=f"{limit_kph} {metric}")

  def test_the_target_rounds_as_the_stored_limit_does(self):
    sla = self.active_at(65)
    self.sample(sla, 65, 72, kept_mph=71.49999, n=1)
    self.sample(sla, 60, 72, kept_mph=71.49999, n=1)
    self.assertEqual(round(sla.output_v_target * CV.MS_TO_MPH), round(sla.bp_no_confirm.written_kph(sla) * CV.KPH_TO_MPH))
    sla = self.sla()
    self.assertTrue(self.sample(sla, 8, 12, n=40) in ACTIVE_STATES)                     # under the lowest set speed, 12 mph
    self.assertAlmostEqual(sla.output_v_target, 8 * CV.MPH_TO_MS)

  def test_asked_about_only_from_the_chosen_change_up(self):
    for confirm, limit_mph, asked in ((20, 64, False), (20, 65, True), (20, 26, False), (20, 25, True), (5, 49, False), (5, 50, True),
                                      (95, 85, False), (no_confirm.CONFIRM_NEVER, 12, False)):
      with self.subTest(confirm=confirm, limit_mph=limit_mph):
        sla = self.active_at(45, confirm=confirm)
        self.assertEqual(self.sample(sla, limit_mph, 45) == SlaState.preActive, asked)
        self.assertEqual((sla.is_enabled, sla.is_active), (True, not asked))
        self.assertEqual(sla.output_v_target == speed_limit_assist.V_CRUISE_UNSET, asked)   # asked about: the set speed stays

  def test_the_change_is_counted_in_the_cars_unit_and_as_the_set_speed_will_show_it(self):
    sla = self.active_at(60, confirm=20, metric=True)                    # 60 to 45 mph is 15 mph and 25 km/h
    self.assertEqual(self.sample(sla, 45, 60), SlaState.preActive)
    self.assertTrue(self.sample(self.active_at(60, confirm=20), 45, 60) in ACTIVE_STATES)
    # 5 mph is stored and shown as the lowest set speed, 12 mph: 19 from 31, not 26
    self.assertTrue(self.sample(self.active_at(31, confirm=20), 5, 31) in ACTIVE_STATES)
    self.assertEqual(self.sample(self.active_at(32, confirm=20), 5, 32), SlaState.preActive)
    # the highest position asks about nothing, also where a change can be that large: 145 to 32 km/h
    self.assertTrue(self.sample(self.active_at(90, confirm=no_confirm.CONFIRM_NEVER, metric=True), 20, 90) in ACTIVE_STATES)
    self.assertEqual(self.sample(self.active_at(90, confirm=95, metric=True), 20, 90), SlaState.preActive)

  def test_asked_about_at_an_engage_too(self):
    sla = self.sla(confirm=15)
    self.assertEqual(self.sample(sla, 45, 60, n=10), SlaState.disabled)
    self.assertEqual(self.sample(sla, 45, 60, n=2), SlaState.preActive)
    sla = self.sla(confirm=15)
    self.sample(sla, 45, 59, n=10)
    self.assertTrue(self.sample(sla, 45, 59, n=2) in ACTIVE_STATES)

  def test_the_prompt_runs_for_as_long_as_speed_limit_assists_own(self):
    sla = self.asked_about(45, 70, confirm=10)
    samples = int(no_confirm.ASK_TIME / speed_limit_assist.DT_MDL)
    self.assertEqual(self.sample(sla, 45, 70, n=samples - 1), SlaState.preActive)
    self.assertEqual(self.sample(sla, 45, 70), SlaState.inactive)
    self.assertFalse(sla.is_enabled)
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 70))
    self.sample(sla, 0, 70, kept_mph=45, n=40)                           # back after a short gap: not asked about again
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 70))
    self.assertTrue(self.sample(sla, 65, 70) in ACTIVE_STATES)           # another limit, a small change: taken

  def test_a_press_while_the_prompt_shows(self):
    sla = self.asked_about(45, 70, confirm=10)
    self.assertEqual(self.sample(sla, 45, 71), SlaState.inactive)        # away from it: declined
    self.assert_stays_inactive(lambda: self.sample(sla, 45, 71))
    sla = self.asked_about(45, 70, confirm=10)
    for set_mph in (69, 60, 50, 46):                                     # toward it, by hand: neither an answer nor a no
      self.assertEqual(self.sample(sla, 45, set_mph), SlaState.preActive)
    self.assertTrue(self.sample(sla, 45, 45) in ACTIVE_STATES)           # brought all the way: taken
    sla = self.asked_about(45, 70, confirm=10, shown=self.ANSWERABLE)
    sla.update_buttons(1 << ButtonType.decelCruise)                      # a Set- release with the prompt up: confirmed
    self.assertTrue(self.sample(sla, 45, 70) in ACTIVE_STATES)
    sla = self.asked_about(45, 70, confirm=10, shown=self.ANSWERABLE)
    sla.update_buttons(1 << ButtonType.accelCruise)                      # a Set+ release is not a yes to a lower limit
    self.assertEqual(self.sample(sla, 45, 70), SlaState.preActive)

  def test_a_release_as_the_prompt_comes_up_is_not_an_answer(self):
    for shown in range(self.ANSWERABLE + 3):                             # the button went down before the prompt showed
      with self.subTest(shown=shown):
        sla = self.asked_about(45, 70, confirm=10, shown=shown)
        sla.update_buttons(1 << ButtonType.decelCruise)
        self.assertEqual(self.sample(sla, 45, 70) in ACTIVE_STATES, shown >= self.ANSWERABLE)
        self.assertEqual(self.sample(sla, 45, 70, n=5) in ACTIVE_STATES, shown >= self.ANSWERABLE)   # nor a moment later

  def test_a_confirmed_limit_whose_write_is_lost_to_the_press_is_not_asked_about_again(self):
    sla = self.asked_about(45, 70, confirm=10, shown=self.ANSWERABLE)
    sla.update_buttons(1 << ButtonType.decelCruise)
    self.assertTrue(self.sample(sla, 45, 70) in ACTIVE_STATES)
    seen = [self.sample(sla, 45, 69) for _ in range(40)]                 # the press still followed: the write never shows
    self.assertEqual(seen.count(SlaState.preActive), 0)
    self.assertEqual(seen[-1], SlaState.inactive)                        # written once more, then the driver's
    self.assertTrue(any(a == SlaState.inactive and b in ACTIVE_STATES for a, b in itertools.pairwise(seen)))

    sla = self.asked_about(45, 70, confirm=10, shown=self.ANSWERABLE)    # a still lower limit on the sample of that second
    sla.update_buttons(1 << ButtonType.decelCruise)                      # write is a new one: asked about
    while self.sample(sla, 45, 69) != SlaState.inactive:
      pass
    self.assertTrue(sla.bp_no_confirm.write_again)
    self.assertEqual(self.sample(sla, 30, 69), SlaState.preActive)

  def test_a_press_for_one_limit_does_not_answer_the_next(self):
    sla = self.asked_about(45, 70, confirm=10, shown=self.ANSWERABLE)
    sla.update_buttons(1 << ButtonType.decelCruise)                      # and on that sample a still lower limit
    self.assertEqual(self.sample(sla, 35, 70), SlaState.preActive)
    self.assertEqual(self.sample(sla, 35, 70, n=5), SlaState.preActive)

  def test_another_limit_while_the_prompt_shows(self):
    samples = int(no_confirm.ASK_TIME / speed_limit_assist.DT_MDL)
    sla = self.asked_about(45, 70, confirm=10)
    self.assertTrue(self.sample(sla, 65, 70) in ACTIVE_STATES)           # a near one is taken
    sla = self.asked_about(45, 70, confirm=10)
    self.sample(sla, 45, 70, n=samples - 10)
    self.assertEqual(self.sample(sla, 35, 70), SlaState.preActive)       # a far one is asked about afresh, for the full time
    self.assertEqual(self.sample(sla, 35, 70, n=samples - 1), SlaState.preActive)
    self.assertEqual(self.sample(sla, 35, 70), SlaState.inactive)
    sla = self.asked_about(45, 70, confirm=10)                           # with a press on the same sample: a lower limit
    self.assertEqual(self.sample(sla, 35, 69), SlaState.preActive)       # still counts, asked about or taken,
    self.assertTrue(self.sample(self.asked_about(45, 70, confirm=10), 62, 69) in ACTIVE_STATES)
    sla = self.asked_about(65, 45, confirm=10)                           # and a higher one does not override the press
    self.assertEqual(self.sample(sla, 50, 44), SlaState.inactive)
    self.assert_stays_inactive(lambda: self.sample(sla, 50, 44))
    sla = self.asked_about(45, 70, confirm=10)                           # the limit going away ends the prompt, and its
    self.assertEqual(self.sample(sla, 0, 70, kept_mph=45), SlaState.inactive)  # return is asked about again
    self.assertEqual(self.sample(sla, 45, 70), SlaState.preActive)
    sla = self.asked_about(45, 70, confirm=10)                           # cruise off ends it too
    self.assertEqual(self.sample(sla, 45, 70, engaged=False), SlaState.disabled)
    self.assertFalse(sla.bp_no_confirm.asking)

  def test_turned_off_while_the_prompt_shows_it_runs_out_as_speed_limit_assists_own(self):
    sla = self.asked_about(45, 70, confirm=10)
    turn_on(False)
    seen = [self.sample(sla, 45, 70) for _ in range(200)]
    self.assertFalse(sla.bp_no_confirm.on)
    self.assertEqual(set(seen), {SlaState.preActive, SlaState.inactive})
    self.assertEqual(seen.index(SlaState.inactive), int(no_confirm.ASK_TIME / speed_limit_assist.DT_MDL) - 1)

  def test_turned_on_with_speed_limit_assists_own_prompt_showing(self):
    sla = self.sla(on=False, confirm=10)
    while self.sample(sla, 45, 70) != SlaState.preActive:
      pass
    turn_on(True)
    seen = [self.sample(sla, 45, 70) for _ in range(200)]                # a big change: still asked about, then left
    self.assertTrue(sla.bp_no_confirm.on)
    self.assertEqual(set(seen), {SlaState.preActive, SlaState.inactive})
    self.assertFalse(any(state in ACTIVE_STATES for state in seen))

  def test_other_cars_and_builds_are_unchanged(self):
    for setup in ({"car_name": HYUNDAI.HYUNDAI_SONATA}, {"icbm": False}):  # another brand with ICBM on; a Ford with it off
      with self.subTest(setup=setup):
        turn_on()
        sla = self.sla(**setup)
        self.assertIsNone(sla.bp_no_confirm)
        self.assertNotEqual(self.sample(sla, 45, 60, n=100), SlaState.active)
    with mock.patch.object(speed_limit_assist, "is_bluepilot", return_value=False):
      sla = self.sla()
      self.assertIsNone(sla.bp_no_confirm)
      self.assertNotEqual(self.sample(sla, 45, 60, n=100), SlaState.active)

  def test_the_ford_it_applies_to(self):
    sla = self.sla()
    self.assertIsNotNone(sla.bp_no_confirm)
    self.assertFalse(sla.pcm_op_long)               # openpilot keeps the set speed in both modes
    self.assertEqual(sla.bp_icbm_op_long, self.OP_LONG)
    self.assertTrue(no_confirm.applies(sla.CP, sla.CP_SP))

  def test_the_constants_it_repeats(self):
    self.assertEqual(no_confirm.ACTIVE, ACTIVE_STATES)
    self.assertEqual(no_confirm.V_CRUISE_MAX, V_CRUISE_MAX)
    self.assertEqual(no_confirm.ENGAGE_GUARD, speed_limit_assist.DISABLED_GUARD_PERIOD)
    self.assertEqual(no_confirm.ASK_TIME, speed_limit_assist.PRE_ACTIVE_GUARD_PERIOD[False])


class TestLimitToClusterFordAcc(TestLimitToCluster):
  """The same drives on Ford's own ACC with ICBM on."""
  OP_LONG = False


class TestStatesFordAcc(TestStates):
  """The same states on Ford's own ACC with ICBM on."""
  OP_LONG = False


class TestShown(OpenpilotTestCase):
  def test_available(self):
    ford = NS(brand="ford", pcmCruise=True)
    self.assertTrue(no_confirm.available(ford, has_icbm=True))
    self.assertFalse(no_confirm.available(None, True))
    self.assertFalse(no_confirm.available(NS(brand="hyundai", pcmCruise=True), True))
    self.assertFalse(no_confirm.available(NS(brand="ford", pcmCruise=False), True))
    self.assertFalse(no_confirm.available(ford, False))

  def test_shown_where_it_applies(self):
    # the settings go by the brand and the ICBM toggle, a drive by the car's parameters: the same cars
    for car_name in (EXPEDITION, HYUNDAI.HYUNDAI_SONATA):
      for op_long in (True, False):
        for icbm in (True, False):
          with self.subTest(car=car_name, op_long=op_long, icbm=icbm):
            CI, params = setup_car(car_name, op_long=op_long, icbm=icbm)
            has_icbm = CI.CP_SP.intelligentCruiseButtonManagementAvailable and params.get_bool("IntelligentCruiseButtonManagement")
            self.assertEqual(no_confirm.available(CI.CP, has_icbm), no_confirm.applies(CI.CP, CI.CP_SP))

  def test_the_comma_3x_page(self):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts import speed_limit_settings as page
    for has_icbm, has_long, mode, shown, enabled in ((True, True, 3, True, True), (True, False, 3, True, True), (True, True, 2, True, False),
                                                     (False, True, 3, False, True), (False, False, 3, False, True)):
      with self.subTest(has_icbm=has_icbm, has_long=has_long, mode=mode):
        layout = page.SpeedLimitSettingsLayout.__new__(page.SpeedLimitSettingsLayout)
        for on in (True, False):
          for name in ("_no_confirm", "_confirm_change", "_speed_limit_mode", "_speed_limit_value_offset"):
            setattr(layout, name, mock.MagicMock())
          params = mock.MagicMock(get=lambda key, return_default=False, mode=mode: mode if key == "SpeedLimitMode" else 0,
                                  get_bool=lambda key, on=on: on and key == no_confirm.PARAM)
          ui = NS(CP=NS(brand="ford", pcmCruise=True), CP_SP=NS(), has_icbm=has_icbm, has_longitudinal_control=has_long, is_sp_release=False, params=params)
          with mock.patch.object(page, "ui_state", ui):
            layout._update_state()
          layout._no_confirm.set_visible.assert_called_once_with(shown)
          layout._no_confirm.action_item.set_enabled.assert_called_once_with(enabled)
          layout._confirm_change.set_visible.assert_called_once_with(shown and on)   # only with the first setting on
          layout._confirm_change.action_item.set_enabled.assert_called_once_with(enabled)

  def test_the_comma_3x_page_shows_a_change_made_elsewhere(self):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts import speed_limit_settings as page
    layout = page.SpeedLimitSettingsLayout.__new__(page.SpeedLimitSettingsLayout)
    for name in ("_no_confirm", "_confirm_change", "_speed_limit_mode", "_scroller"):
      setattr(layout, name, mock.MagicMock())
    for on, confirm in ((True, 25), (False, no_confirm.CONFIRM_NEVER)):
      turn_on(on, confirm)
      with mock.patch.object(page, "ui_state", NS(params=Params())):
        layout.show_event()
      layout._no_confirm.action_item.set_state.assert_called_with(on)
      layout._confirm_change.action_item.set_value.assert_called_with(confirm)

  def test_the_comma_3x_page_names_the_highest_position(self):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts import speed_limit_settings as page
    label = page.SpeedLimitSettingsLayout._bp_confirm_change_label
    for metric, unit in ((False, "mph"), (True, "km/h")):
      with mock.patch.object(page, "ui_state", NS(is_metric=metric)):
        self.assertEqual((label(5), label(95), label(no_confirm.CONFIRM_NEVER)), (f"5 {unit}", f"95 {unit}", "Never"))

  def test_the_comma_3x_page_offers_the_positions_the_drive_reads(self):
    from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts import speed_limit_settings as page
    with mock.patch.object(page, "option_item_sp") as option, mock.patch.object(page, "toggle_item_sp"), \
         mock.patch.object(page, "multiple_button_item_sp"), mock.patch.object(page, "simple_button_item_sp"), \
         mock.patch.object(page, "LineSeparatorSP"):
      layout = page.SpeedLimitSettingsLayout.__new__(page.SpeedLimitSettingsLayout)
      layout._policy_layout = mock.MagicMock()
      items = layout._initialize_items()
    ours = next(call.kwargs for call in option.call_args_list if call.kwargs["param"] == no_confirm.CONFIRM_PARAM)
    self.assertEqual((ours["min_value"], ours["max_value"], ours["value_change_step"]),
                     (no_confirm.CONFIRM_MIN, no_confirm.CONFIRM_NEVER, no_confirm.CONFIRM_STEP))
    self.assertEqual(items[1:3], [layout._no_confirm, layout._confirm_change])   # under the mode they belong to

  def test_companion_can_change_both_while_driving(self):
    from openpilot.bluepilot.backend import companion_settings
    self.assertTrue({no_confirm.PARAM, no_confirm.CONFIRM_PARAM} <= set(companion_settings.LIVE_DRIVING_KEYS))

  def test_sunnylink_says_the_same_as_the_comma(self):
    def find(node, key=no_confirm.PARAM):
      if isinstance(node, dict):
        if node.get("key") == key and "widget" in node:
          return node
        node = list(node.values())
      return next((hit for child in node if (hit := find(child, key))), None) if isinstance(node, list) else None
    with open(SETTINGS_UI) as f:
      item = find(json.load(f))
    self.assertEqual((item["title"], item["description"]), (no_confirm.TITLE, no_confirm.DESCRIPTION))
    rules = {rule["field"]: rule["equals"] for rule in item["visibility"]}
    self.assertEqual(rules, {"brand": "ford", "pcm_cruise": True, "has_icbm": True})
    self.assertEqual(item["enablement"], [{"type": "param_compare", "key": "SpeedLimitMode", "op": ">", "value": 2}])

    with open(SETTINGS_UI) as f:
      item = find(json.load(f), no_confirm.CONFIRM_PARAM)
    self.assertEqual((item["title"], item["description"]), (no_confirm.CONFIRM_TITLE, no_confirm.CONFIRM_DESCRIPTION))
    self.assertEqual((item["widget"], item["min"], item["max"], item["step"]),
                     ("option", no_confirm.CONFIRM_MIN, no_confirm.CONFIRM_NEVER, no_confirm.CONFIRM_STEP))
    self.assertEqual(item["unit"], {"metric": "km/h", "imperial": "mph"})
    shown = [rule for rule in item["visibility"] if rule["type"] == "capability"]
    self.assertEqual({rule["field"]: rule["equals"] for rule in shown}, {"brand": "ford", "pcm_cruise": True, "has_icbm": True})
    self.assertEqual([rule for rule in item["visibility"] if rule["type"] != "capability"],
                     [{"type": "param", "key": no_confirm.PARAM, "equals": True}])
    self.assertEqual(item["enablement"], [{"type": "param_compare", "key": "SpeedLimitMode", "op": ">", "value": 2}])


