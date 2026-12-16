import math
import struct
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth import mount_level, parked_cameras


def event(vector, timestamp=1_000_000_000):
  sensor = SimpleNamespace(which=lambda: "acceleration", timestamp=timestamp, acceleration=SimpleNamespace(v=vector))
  return SimpleNamespace(valid=True, accelerometer=sensor)


class TestMountLevel(unittest.TestCase):
  def test_device_axes_and_wire_format(self):
    # locationd maps the sensor to [-v2, -v1, -v0]. A level device measures upward acceleration.
    for vector, expected in [
      ((9.81, 0, 0), (0, 0)), ((8.4957, 0, -4.905), (3000, 0)), ((8.4957, -4.905, 0), (0, -3000)),
      ((8.4957, 4.905, 0), (0, 3000)), ((8.4957, 0, 4.905), (-3000, 0)),
    ]:
      self.assertEqual(mount_level.reading(event(vector), 1_050_000_000), struct.pack(">hh", *expected))

  def test_no_stale_invalid_or_moving_readings(self):
    invalid = event([9.81, 0, 0])
    invalid.valid = False
    for msg in (None, invalid, event([9.81, 0]), event([math.nan, 0, 0]), event([9.81, 0, 0], 1), event([9.81, 0, 0], 2_000_000_000)):
      self.assertEqual(mount_level.reading(msg, 1_010_000_000), mount_level.WAITING)
    for vector in ([12, 0, 0], [0, 0, 0], [0, 0, 9.81]):
      self.assertEqual(mount_level.reading(event(vector), 1_010_000_000), mount_level.MOVING)

  def test_stream_uses_one_conflated_socket_and_a_separate_lease(self):
    from openpilot.cereal import messaging
    level = mount_level.MountLevel()
    with (patch.object(parked_cameras, "request", side_effect=[True, False]) as request,
          patch.object(parked_cameras, "stop") as release,
          patch("bluepilot.system.bluetooth.camera.queue_path", side_effect=["/missing/accelerometer", __file__]),
          patch.object(messaging, "sub_sock") as socket,
          patch.object(messaging, "recv_one_or_none", return_value=None),
          patch.object(mount_level.time, "monotonic", side_effect=[10, 10.5, 13])):
      self.assertEqual(level.sample(), mount_level.WAITING)
      socket.assert_not_called()
      self.assertEqual(level.sample(), mount_level.WAITING)
      socket.assert_called_once_with("accelerometer", conflate=True)
      request.assert_called_once_with(path=mount_level.REQUEST)
      self.assertNotEqual(mount_level.REQUEST, parked_cameras.REQUEST)
      self.assertEqual(level.sample(), mount_level.EXPIRED)
      level.close()
      level.close()
      release.assert_called_once_with(path=mount_level.REQUEST)
      self.assertIsNone(level.socket)

  def test_manager_preserves_driving_and_never_asks_for_a_camera(self):
    from openpilot.system.manager import process_config
    from bluepilot.system.bluetooth.tests.test_parked_cameras import ParamsStub

    procs = {proc.name: proc for proc in process_config.procs}
    with patch.object(parked_cameras, "watching", side_effect=lambda path: path == mount_level.REQUEST):
      self.assertTrue(procs["sensord"].should_run(False, ParamsStub(), None))
      self.assertFalse(procs["camerad"].should_run(False, ParamsStub(), SimpleNamespace(notCar=False)))
    with patch.object(parked_cameras, "watching", return_value=False):
      self.assertFalse(procs["sensord"].should_run(False, ParamsStub(), None))
      self.assertTrue(procs["sensord"].should_run(True, ParamsStub(), None))
