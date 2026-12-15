"""BluePilot: the park sensors overlay (onroad/park_sensors_bp.py)."""
import math
import unittest
from unittest import mock

import raylib_nb as rl

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.bp.onroad.park_sensors_bp import (CROSS_TRAFFIC_FLASH_S, FADE_IN_S, HOLD_S, ParkSensorsOverlay, ParkZones,
                                                               band, draw_cross_traffic, is_reverse_gear_alert, layout,
                                                               reverse_layout, zone_arcs, zones_from_park_aid)
from openpilot.selfdrive.ui.onroad.alert_renderer import ALERT_CRITICAL_REBOOT, Alert


class FakeParams:
  def __init__(self, on: bool):
    self.on = on

  def get_bool(self, key):
    assert key == "BPParkSensors"
    return self.on


class FakeSM:
  def __init__(self, front=(15,) * 4, rear=(15,) * 4, status=1, available=True, gear=None,
               left_alert=False, right_alert=False):
    self.msg = messaging.new_message("carStateBP")
    aid = self.msg.carStateBP.parkAid
    aid.dataAvailable = available
    aid.frontStatus = aid.rearStatus = status
    aid.frontZones, aid.rearZones = list(front), list(rear)
    self.msg.carStateBP.crossTraffic.leftAlert = left_alert
    self.msg.carStateBP.crossTraffic.rightAlert = right_alert
    self.recv_frame = {"carStateBP": 10}
    self.alive = {"carStateBP": True}
    self.valid = {"carStateBP": True}
    self.cs = messaging.new_message("carState")
    if gear is not None:
      self.cs.carState.gearShifter = gear
      self.recv_frame["carState"] = 10
      self.alive["carState"] = self.valid["carState"] = True

  def __getitem__(self, key):
    return getattr(self.cs if key == "carState" else self.msg, key)


class TestBands(unittest.TestCase):
  def test_steps_to_bands(self):
    self.assertEqual([band(z) for z in range(16)], [0, 3, 3, 3, 3, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 0])

  def test_something_near_only_from_sensors_that_are_on(self):
    self.assertTrue(ParkZones(rear=(15, 15, 9, 15), rear_ok=True).something_near)
    self.assertFalse(ParkZones(rear=(15, 15, 9, 15), rear_ok=False).something_near)
    self.assertFalse(ParkZones((15,) * 4, (15,) * 4, True, True).something_near)
    self.assertTrue(ParkZones((15,) * 4, (15,) * 4, True, True).active)


class TestZonesFromCarState(unittest.TestCase):
  def test_zones_and_status(self):
    zones = zones_from_park_aid(FakeSM((15, 15, 3, 7), (12, 15, 15, 15))["carStateBP"].parkAid)
    self.assertEqual((zones.front, zones.rear, zones.front_ok, zones.rear_ok), ((15, 15, 3, 7), (12, 15, 15, 15), True, True))

  def test_faulted_or_missing_shows_nothing(self):
    self.assertFalse(zones_from_park_aid(FakeSM((3,) * 4, (3,) * 4, status=3)["carStateBP"].parkAid).something_near)
    self.assertEqual(zones_from_park_aid(FakeSM((3,) * 4, (3,) * 4, available=False)["carStateBP"].parkAid), ParkZones())


class TestZonePlacement(unittest.TestCase):
  def test_each_zone_drawn_on_its_side(self):
    # front up: the driver's left zones draw left of the truck's center line, the right ones right of it,
    # the front ones above the truck's middle and the rear ones below it
    lo = layout(rl.Rectangle(0, 0, 2160, 1080))
    middle = lo.truck.y + lo.truck.height / 2
    arcs = zone_arcs(lo, ParkZones((1, 2, 3, 4), (5, 6, 7, 8), True, True))
    self.assertEqual([z for _, _, z, _ in arcs], [1, 2, 3, 4, 5, 6, 7, 8])
    for i, (center, (a0, a1), _, _) in enumerate(arcs):
      mid = math.radians((a0 + a1) / 2)
      x, y = center.x + 120 * math.cos(mid), center.y + 120 * math.sin(mid)
      with self.subTest(zone=i):
        self.assertEqual(x < lo.cx, i % 4 < 2)
        self.assertEqual(y < middle, i < 4)

  def test_inside_the_view(self):
    rect = rl.Rectangle(30, 30, 2100, 1020)
    lo = layout(rect)
    self.assertGreaterEqual(lo.x, rect.x)
    self.assertGreaterEqual(lo.y, rect.y)
    self.assertLessEqual(lo.x + lo.w, rect.x + rect.width)
    self.assertLessEqual(lo.y + lo.h, rect.y + rect.height)

  def test_reverse_fills_the_right_half(self):
    rect = rl.Rectangle(30, 30, 2100, 1020)
    lo = reverse_layout(rect)
    self.assertEqual((lo.x, lo.y, lo.w, lo.h), (1080.0, 30.0, 1050.0, 1020.0))
    self.assertGreater(lo.s, 1.5)   # the truck drawn larger than in Drive
    far = (140.0 + 18.0) * lo.s     # the far band's outer radius
    self.assertGreaterEqual(lo.front_c.y - far, rect.y - 0.5)   # the bands stay inside the panel
    self.assertLessEqual(lo.rear_c.y + far, rect.y + rect.height + 0.5)
    self.assertGreaterEqual(lo.cx - far, lo.x)
    # the alert, on a wider rect (the confidence ball strip too), ends where the panel starts
    alert = ParkSensorsOverlay(FakeParams(True)).alert_rect(rl.Rectangle(0, 30, 2130, 1020), rect)
    self.assertEqual((alert.x, alert.width), (0.0, 1080.0))


class TestOverlay(unittest.TestCase):
  NEAR = {"front": (15, 15, 3, 15)}

  def _run(self, overlay, sm, t0, seconds, dt=1 / 20):
    t = t0
    while t < t0 + seconds - 1e-9:
      t += dt
      overlay.update(sm, 0, now=t)
    return t

  def test_off_by_default_setting_never_shows(self):
    overlay = ParkSensorsOverlay(FakeParams(False))
    self._run(overlay, FakeSM(**self.NEAR), 0.0, 2.0)
    self.assertFalse(overlay.visible)

  def test_shows_while_near_and_holds_then_fades(self):
    overlay = ParkSensorsOverlay(FakeParams(True))
    t = self._run(overlay, FakeSM(), 0.0, 1.0)
    self.assertFalse(overlay.visible)  # the sensors on, nothing near
    t = self._run(overlay, FakeSM(**self.NEAR), t, 0.5)
    self.assertEqual(overlay._alpha, 1.0)
    t = self._run(overlay, FakeSM(), t, HOLD_S - 0.2)
    self.assertEqual(overlay._alpha, 1.0)  # held: a zone at a band's edge flickers between near and clear
    self._run(overlay, FakeSM(), t, 1.0)
    self.assertFalse(overlay.visible)

  def test_reverse_shows_while_on_and_over_the_alerts(self):
    reverse, drive = car.CarState.GearShifter.reverse, car.CarState.GearShifter.drive
    overlay = ParkSensorsOverlay(FakeParams(True))
    t = self._run(overlay, FakeSM(gear=drive), 0.0, 1.0)
    self.assertFalse(overlay.visible)  # Drive, all clear: hidden
    self.assertFalse(overlay.over_alerts)
    t = self._run(overlay, FakeSM(gear=reverse), t, 0.5)
    self.assertEqual(overlay._alpha, 1.0)  # Reverse, all clear: shown...
    self.assertTrue(overlay.over_alerts)   # ...over the Reverse Gear alert
    t = self._run(overlay, FakeSM(gear=drive, **self.NEAR), t, 0.5)
    self.assertTrue(overlay.visible)       # Drive, something near: shown, under the alerts
    self.assertFalse(overlay.over_alerts)
    self._run(overlay, FakeSM(status=0, gear=reverse), t, HOLD_S + 1.0)
    self.assertFalse(overlay.visible)      # Reverse with the sensors off: nothing

  def test_a_stale_or_invalid_reading_clears(self):
    for key in ("alive", "valid"):
      with self.subTest(lost=key):
        overlay = ParkSensorsOverlay(FakeParams(True))
        sm = FakeSM(**self.NEAR)
        t = self._run(overlay, sm, 0.0, 0.5)
        self.assertTrue(overlay.visible)
        getattr(sm, key)["carStateBP"] = False   # the message stops arriving, or arrives invalid
        t = self._run(overlay, sm, t, 0.05)
        self.assertTrue(overlay.visible)         # the panel fades out...
        self.assertEqual(overlay._shown, ParkZones())   # ...showing no reading from the first frame
        self._run(overlay, sm, t, HOLD_S + 1.0)
        self.assertFalse(overlay.visible)        # its last obstacle is not held on screen

  def test_splits_only_with_the_reverse_gear_alert(self):
    gear = Alert(text1="Reverse\nGear", size=3, status=0)
    self.assertTrue(is_reverse_gear_alert(gear, "reverseGear/permanent"))
    self.assertTrue(is_reverse_gear_alert(gear, "silentReverseGear/permanent"))
    self.assertFalse(is_reverse_gear_alert(Alert(text1="Parking Brake", size=3, status=0), "parkBrake/permanent"))
    # selfdrived stopped in Reverse: the UI's own reboot alert (normal status) from the last selfdriveState
    self.assertFalse(is_reverse_gear_alert(ALERT_CRITICAL_REBOOT, "reverseGear/permanent"))
    self.assertFalse(is_reverse_gear_alert(None, "reverseGear/permanent"))

  def test_reverse_needs_a_live_gear(self):
    overlay = ParkSensorsOverlay(FakeParams(True))
    sm = FakeSM(gear=car.CarState.GearShifter.reverse)
    sm.alive["carState"] = False
    self._run(overlay, sm, 0.0, 0.5)
    self.assertFalse(overlay.reverse)

  def test_nothing_before_this_drive_s_first_car_state(self):
    overlay = ParkSensorsOverlay(FakeParams(True))
    sm = FakeSM(**self.NEAR)
    t = 0.0
    for _ in range(20):
      t += 0.05
      overlay.update(sm, started_frame=10, now=t)  # recv_frame 10 is not after the start
    self.assertFalse(overlay.visible)

  def test_cross_traffic_reverse_visibility_flash_and_alpha(self):
    reverse, drive = car.CarState.GearShifter.reverse, car.CarState.GearShifter.drive
    rect = rl.Rectangle(0, 0, 2160, 1080)

    # hidden when setting off or in Drive
    off = ParkSensorsOverlay(FakeParams(False))
    self._run(off, FakeSM(available=False, gear=reverse, right_alert=True), 0.0, 0.5)
    self.assertFalse(off.visible)

    overlay = ParkSensorsOverlay(FakeParams(True))
    self._run(overlay, FakeSM(available=False, gear=drive, right_alert=True), 0.0, 0.5)
    self.assertFalse(overlay.visible)

    # shows in Reverse even without park aid, fades with self._alpha, and respects flash duty cycle
    sm = FakeSM(available=False, gear=reverse, left_alert=True)
    overlay.update(sm, 0, now=1.0)
    # The first update uses the capped 100 ms step. Another 50 ms completes the fade.
    self.assertTrue(0.0 < overlay._alpha < 1.0)
    self.assertAlmostEqual(overlay._alpha, 0.1 / FADE_IN_S)
    with mock.patch("openpilot.selfdrive.ui.bp.onroad.park_sensors_bp.draw_park_sensors"), \
         mock.patch("openpilot.selfdrive.ui.bp.onroad.park_sensors_bp.draw_cross_traffic") as draw_cta:
      overlay.render(rect)
      draw_cta.assert_called_once()
      self.assertEqual(draw_cta.call_args.args[1], -1)
      self.assertAlmostEqual(draw_cta.call_args.args[2], overlay._alpha)

    overlay.update(sm, 0, now=1.05)
    self.assertAlmostEqual(overlay._alpha, 1.0)

    # second half of flash period suppresses draw_cross_traffic
    overlay.update(sm, 0, now=1.0 + CROSS_TRAFFIC_FLASH_S * 0.75)
    with mock.patch("openpilot.selfdrive.ui.bp.onroad.park_sensors_bp.draw_park_sensors"), \
         mock.patch("openpilot.selfdrive.ui.bp.onroad.park_sensors_bp.draw_cross_traffic") as draw_cta:
      overlay.render(rect)
      draw_cta.assert_not_called()

    # draw_cross_traffic scales every color's alpha byte by alpha (no hardcoded 255)
    with mock.patch.object(rl, "draw_rectangle_rounded") as draw_rect, \
         mock.patch.object(rl, "draw_rectangle_rounded_lines_ex") as draw_lines, \
         mock.patch.object(rl, "draw_line_ex") as draw_line, \
         mock.patch.object(rl, "draw_circle_v") as draw_circle:
      draw_cross_traffic(rect, 1, alpha=0.5)
      alphas = [c.args[-1].a for m in (draw_rect, draw_lines, draw_line, draw_circle) for c in m.call_args_list]
      self.assertTrue(alphas and all(a == 127 for a in alphas))

    # stale carStateBP clears active cross-traffic sides
    sm.alive["carStateBP"] = False
    overlay.update(sm, 0, now=2.0)
    self.assertEqual(overlay._cross_traffic_started, {})


class TestSetting(unittest.TestCase):
  def test_off_by_default(self):
    # a fresh install: the setting reads off, and the overlay stays hidden with something near
    with OpenpilotPrefix():
      params = Params()
      self.assertIs(params.get_default_value("BPParkSensors"), False)
      self.assertFalse(params.get_bool("BPParkSensors"))
      overlay = ParkSensorsOverlay(params)
      sm, t = FakeSM(front=(15, 15, 2, 15)), 0.0
      for _ in range(20):
        t += 0.05
        overlay.update(sm, 0, now=t)
      self.assertFalse(overlay.visible)

  def test_in_the_bluepilot_panel(self):
    import inspect
    from openpilot.selfdrive.ui.bp.layouts.settings import bluepilot
    src = inspect.getsource(bluepilot.BluePilotLayout)
    for code in ('("BPParkSensors", self._park_sensors)',  # refreshed with the other toggles
                 'self._toggle_callback(state, "BPParkSensors")'):
      self.assertTrue(code in src, code)


if __name__ == "__main__":
  unittest.main()
