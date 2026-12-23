from typing import Any, cast

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.bluepilot.selfdrive.controls.personality_bp import GAP_ORDER, SETTINGS_NAMES, SETTINGS_ORDER, lead_distance_bars, next_closer
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW, get_jerk_factor
from openpilot.selfdrive.controls.lib.accel_boost import get_accel_boost

P = log.LongitudinalPersonality


class TestPersonalityBP(OpenpilotTestCase):
  def test_following_times(self):
    times = {P.relaxed: 1.45, P.standard: 1.45, P.aggressive: 1.25, P.yolo: 1.0, P.texas: 0.75}
    for personality, t_follow in times.items():
      assert get_T_FOLLOW(personality) == t_follow

  def test_gap_order_tightens(self):
    times = [get_T_FOLLOW(p) for p in GAP_ORDER]
    assert times == sorted(times, reverse=True)
    assert set(GAP_ORDER) == set(P.schema.enumerants.values())

  def test_jerk_and_boost_cover_every_personality(self):
    for personality in GAP_ORDER:
      get_jerk_factor(personality)
      get_accel_boost(personality)
    assert get_jerk_factor(P.yolo) == get_jerk_factor(P.texas) == get_jerk_factor(P.aggressive) == 0.5
    assert get_accel_boost(P.yolo) == get_accel_boost(P.texas) == get_accel_boost(P.aggressive)

  def test_comma_personalities_unchanged(self):
    # the values before YOLO and Texas were added
    assert {p: get_jerk_factor(p) for p in (P.relaxed, P.standard, P.aggressive)} == {P.relaxed: 1.0, P.standard: 1.0, P.aggressive: 0.5}
    assert {p: get_accel_boost(p) for p in (P.relaxed, P.standard, P.aggressive)} == \
      {P.relaxed: (0.0, 0.0), P.standard: (0.15, 0.1), P.aggressive: (0.3, 0.2)}

  def test_distance_button_cycle(self):
    # comma's order kept, YOLO and Texas after Aggressive, back to Relaxed
    p = P.relaxed
    seen = []
    for _ in range(5):
      p = next_closer(p)
      seen.append(p)
    assert seen == [P.standard, P.aggressive, P.yolo, P.texas, P.relaxed]
    assert next_closer(99) == P.relaxed

  def test_ford_five_bars(self):
    bars = {p: lead_distance_bars(p, five_bars=True) for p in GAP_ORDER}
    assert bars == {P.texas: 1, P.yolo: 2, P.aggressive: 3, P.standard: 4, P.relaxed: 5}

  def test_three_bars_unchanged_for_comma_personalities(self):
    bars = {p: lead_distance_bars(p, five_bars=False) for p in GAP_ORDER}
    assert bars == {P.aggressive: 1, P.standard: 2, P.relaxed: 3, P.yolo: 1, P.texas: 1}

  def test_personality_alert_text(self):
    from openpilot.selfdrive.selfdrived.events import personality_changed_alert
    unused = cast(Any, None)  # the alert reads only the personality's name
    texts = {name: personality_changed_alert(unused, unused, unused, False, 0, name).alert_text_1 for name in ('yolo', 'texas', 'aggressive')}
    assert texts == {'yolo': 'Driving Personality: YOLO', 'texas': 'Driving Personality: Texas', 'aggressive': 'Driving Personality: Aggressive'}

  def test_settings_order(self):
    assert SETTINGS_ORDER == (P.texas, P.yolo, P.aggressive, P.standard, P.relaxed)
    assert SETTINGS_NAMES == ('texas', 'yolo', 'aggressive', 'standard', 'relaxed')
