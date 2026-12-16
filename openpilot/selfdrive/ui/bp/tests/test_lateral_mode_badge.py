import unittest

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.bp.lib import lateral_mode_badge as lmb
from openpilot.selfdrive.ui.bp.lib.lateral_mode_badge import PATH_ANGLE_HOLD, LateralBadge


class FakeSM(messaging.SubMaster):
  def __init__(self, mode="curvature", enabled=True, angle=0.0, alive=True):
    m = messaging.new_message("controllerStateBP").controllerStateBP
    m.activeLateralMode = mode
    m.lateral.pathAngleEnabled = enabled
    m.lateral.pathAngle = angle
    self.data = {"controllerStateBP": m}
    self.alive = {"controllerStateBP": alive}


class TestLateralBadge(unittest.TestCase):
  def label(self, b: LateralBadge) -> str | None:
    return lmb._badge(b)[0]

  def test_labels(self):
    for kwargs, label in (({"mode": "openpilot", "enabled": False}, "OP"),
                          ({"mode": "openpilot", "enabled": True}, "OP"),    # stock steering: path angle is not BluePilot's to add
                          ({"enabled": False}, "C"),
                          ({"enabled": True}, "C+A")):
      b = LateralBadge()
      b.update(FakeSM(**kwargs), 0.0)
      with self.subTest(**kwargs):
        self.assertEqual(self.label(b), label)

  def test_blue_while_path_angle_steers(self):
    b = LateralBadge()
    b.update(FakeSM(angle=0.05), 0.0)
    self.assertTrue(b.path_angle_active)
    self.assertEqual(lmb._badge(b), lmb._PATH_ANGLE_ACTIVE)
    b.update(FakeSM(angle=0.0), PATH_ANGLE_HOLD - 0.1)   # held between the frames that carry it
    self.assertTrue(b.path_angle_active)
    b.update(FakeSM(angle=0.0), PATH_ANGLE_HOLD + 0.1)
    self.assertFalse(b.path_angle_active)
    self.assertEqual(lmb._badge(b), lmb._PATH_ANGLE)

  def test_no_message(self):
    b = LateralBadge()
    b.update(FakeSM(angle=0.05), 0.0)
    b.update(FakeSM(alive=False), 0.1)
    self.assertIsNone(b.mode)
    self.assertFalse(b.path_angle_on or b.path_angle_active)


if __name__ == "__main__":
  unittest.main()
