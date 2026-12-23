"""The comma four's Dashboard theme: how it is selected, and the numbers it draws from."""
import math
import unittest
from typing import cast
from unittest import mock

from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib import theme_pack


class _FakeParams:
  def __init__(self, values: dict):
    self._values = values

  def get(self, key):
    return self._values.get(key)

  def get_bool(self, key):
    return bool(self._values.get(key))


def _Params(values: dict) -> Params:
  """A stand-in for Params that reads from a dict."""
  return cast(Params, _FakeParams(values))


class TestDashboardSelection(unittest.TestCase):
  def test_listed_only_when_asked(self):
    assert ("Dashboard", theme_pack.DASHBOARD) not in theme_pack.selector_entries()
    entries = theme_pack.selector_entries(include_dashboard=True)
    assert entries[:3] == [("Off", ""), ("8-Bit Racer", theme_pack.RAD_RACER), ("Dashboard", theme_pack.DASHBOARD)]

  def test_active(self):
    assert theme_pack.dashboard_active(_Params({theme_pack.PARAM_KEY: "dashboard"}))
    assert not theme_pack.dashboard_active(_Params({theme_pack.PARAM_KEY: "rad_racer"}))
    assert not theme_pack.dashboard_active(_Params({}))
    assert not theme_pack.rad_racer_active(_Params({theme_pack.PARAM_KEY: "dashboard"}))

  def test_holiday_pack_never_replaces_it(self):
    params = _Params({theme_pack.PARAM_KEY: "dashboard", theme_pack.AUTO_PARAM_KEY: True})
    with mock.patch.object(theme_pack, "seasonal_pack", return_value="christmas_week"):
      assert theme_pack.dashboard_active(params)
      # while Off still takes the holiday pack
      assert theme_pack._effective_name(_Params({theme_pack.AUTO_PARAM_KEY: True})) == "christmas_week"

  def test_no_pack_while_active(self):
    assert theme_pack._resolve(theme_pack.DASHBOARD) is None

  def test_sunnylink_lists_it_on_a_comma_four_only(self):
    from openpilot.bluepilot.system import sunnylink_settings_bp
    for device, listed in (("mici", True), ("tici", False), ("tizi", False), ("pc", False)):
      with mock.patch("openpilot.common.hardware.HARDWARE.get_device_type", return_value=device):
        values = [o["value"] for o in sunnylink_settings_bp._theme_options()]
      assert (theme_pack.DASHBOARD in values) == listed, device


class TestDashboardNumbers(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    try:
      from openpilot.selfdrive.ui.bp.mici.onroad import dashboard_mici
    except (ImportError, OSError) as e:  # raylib_nb missing on this machine
      raise unittest.SkipTest(f"UI modules don't import here: {e}") from e
    cls.dm = dashboard_mici

  def test_full_scale_is_half_the_larger_panda_limit(self):
    assert self.dm.ACCEL_FULL_SCALE == 1.75
    assert self.dm.bar_fraction(-1.75) == 1.0
    assert self.dm.bar_fraction(1.0) == 1.0 / 1.75
    assert self.dm.bar_fraction(-3.5) == 1.0  # past full scale: pinned
    assert self.dm.bar_fraction(2.0) == 1.0
    assert self.dm.bar_fraction(0.0) == 0.0

  def test_wheel_top_angle(self):
    assert self.dm.screen_angle(0.0) == -90.0      # straight up
    assert self.dm.screen_angle(90.0) == -180.0    # turned left: the top points left
    assert self.dm.screen_angle(-90.0) == 0.0      # turned right: the top points right

  def test_rim_fill_matches_the_wheel_image(self):
    """The blue fill covers the image's rim exactly only while both use the same rim width."""
    import os
    import re
    from openpilot.common.basedir import BASEDIR
    folder = os.path.join(BASEDIR, "bluepilot", "assets", "icons_mici")
    with open(os.path.join(folder, "make_dashboard_wheel.py")) as f:
      match = re.search(r"^RIM_INNER = ([\d.]+)", f.read(), re.M)
    assert match is not None
    drawn = float(match.group(1))
    assert drawn == self.dm.RIM_INNER
    assert os.path.isfile(os.path.join(folder, "dashboard_wheel.png"))
    assert os.path.isfile(os.path.normpath(os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", self.dm.WHEEL_TEXTURE)))

  def test_rim_shows_understeer_counterclockwise_and_oversteer_clockwise(self):
    err, fill = self.dm.steer_error, self.dm.error_fill
    assert fill(err(10.0, 10.0, 1.0)) == (-90.0, -90.0)   # on target: empty at 12 o'clock
    # left turn asked for 10 deg: at 6 the wheel is short (understeer), at 14 it is past (oversteer)
    assert err(10.0, 6.0, 1.0) == 0.5 and fill(0.5) == (-90.0, -180.0)   # counterclockwise, to 9 o'clock
    assert err(10.0, 14.0, 1.0) == -0.5 and fill(-0.5) == (-90.0, 0.0)  # clockwise, to 3 o'clock
    # the same for a right turn
    assert err(-10.0, -6.0, -1.0) == 0.5
    assert err(-10.0, -14.0, -1.0) == -0.5
    # 8 deg is half the rim, to 6 o'clock; more stays there
    assert fill(err(10.0, 2.0, 1.0)) == (-90.0, -270.0)
    assert err(10.0, -20.0, 1.0) == 1.0 and err(10.0, 40.0, 1.0) == -1.0

  def test_turn_direction_holds_near_center(self):
    assert self.dm.turn_sign(3.0, -1.0) == 1.0
    assert self.dm.turn_sign(-3.0, 1.0) == -1.0
    assert self.dm.turn_sign(0.2, -1.0) == -1.0  # inside the deadband: the last direction stays
    assert self.dm.turn_sign(-0.2, 1.0) == 1.0

  def test_target_angle_inverts_controlsd(self):
    """A curvature turned into a wheel angle and back through controlsd's formula gives the curvature again."""
    from opendbc.car.structs import car
    from opendbc.car.vehicle_model import VehicleModel

    # an F-150-sized car (the numbers only need to be plausible)
    cp_capnp = car.CarParams.new_message(wheelbase=3.69, centerToFront=3.69 * 0.44, steerRatio=17.0,
                                         rotationalInertiaPerMass=1.6, tireStiffnessFrontPerMass=45.0,
                                         tireStiffnessRearPerMass=55.0,
                                         steerControlType=car.CarParams.SteerControlType.curvature)

    class Lp:
      steerRatio, stiffnessFactor, angleOffsetDeg, roll = 17.0, 0.9, 1.5, 0.02

    class Cs:
      vEgo = 25.0

    class Cc:
      latActive = True

      class actuators:
        curvature = 0.003
        steeringAngleDeg = 0.0

    sm = {"carControl": Cc, "vehicleParameters": Lp, "carState": Cs}
    fake = mock.MagicMock()
    fake.CP = cp_capnp
    fake.sm.__getitem__.side_effect = sm.__getitem__
    fake.sm.valid = {"carControl": True}
    with mock.patch.object(self.dm, "ui_state", fake):
      angle = self.dm.TargetWheelAngle().update()
    assert angle is not None

    vm = VehicleModel(cp_capnp)
    vm.update_params(Lp.stiffnessFactor, Lp.steerRatio)
    back = -vm.calc_curvature(math.radians(angle - Lp.angleOffsetDeg), Cs.vEgo, Lp.roll)
    assert abs(back - Cc.actuators.curvature) < 1e-9
    assert abs(angle - Lp.angleOffsetDeg) > 1.0  # a real turn, not just the offset

    Cc.latActive = False
    with mock.patch.object(self.dm, "ui_state", fake):
      assert self.dm.TargetWheelAngle().update() is None

    # a CarParams with no geometry (no car fingerprinted) shows no target rather than dividing by zero
    Cc.latActive = True
    fake.CP = car.CarParams.new_message(steerControlType=car.CarParams.SteerControlType.curvature)
    with mock.patch.object(self.dm, "ui_state", fake):
      assert self.dm.TargetWheelAngle().update() is None


if __name__ == "__main__":
  unittest.main()
