"""
JetLink's early warp on BluePilot: the adapter's camera_clients(), which hands JetLink (v0.10.3+) VisionIPC clients of
its own so it can warp a frame as its rows arrive (jetlink_repo/docs/porting.md, "The early warp").

The cameras are a stand-in VisionIpcClient, so nothing here reaches camerad or /dev/shm. Needs the jetlink_repo
checkout (the adapter class is built on JetLink's Stock); without it these skip, and the link-off answers are
test_jetlink.py's.
"""
import sys
import types
import unittest
from unittest import mock

from openpilot.bluepilot import jetlink_adapter
from openpilot.bluepilot.jetlink_adapter.tests.test_jetlink import HAVE_JETLINK, ParamsStoreTest
from openpilot.cereal.visionipc import VisionStreamType

NARROW, WIDE = VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD


def fake_visionipc(streams, connects_after=0):
  """A msgq.visionipc whose camerad offers `streams`; each client connects on its `connects_after`+1th try.
  Returns the module and the clients it made."""
  made = []

  class VisionIpcClient:
    def __init__(self, name, stream, conflate):
      self.name, self.stream, self.conflate, self.tries = name, stream, conflate, 0
      made.append(self)

    @staticmethod
    def available_streams(name, block):
      assert (name, block) == ('camerad', False)
      return set(streams)

    def connect(self, blocking):
      assert blocking is False
      self.tries += 1
      return self.tries > connects_after

  return types.SimpleNamespace(VisionIpcClient=VisionIpcClient), made


@unittest.skipUnless(HAVE_JETLINK, "no jetlink_repo checkout")
class TestCameraClients(ParamsStoreTest):
  def clients(self, streams, connects_after=0):
    module, made = fake_visionipc(streams, connects_after)
    with mock.patch.dict(sys.modules, {'msgq.visionipc': module}), mock.patch('time.sleep'):
      return jetlink_adapter.adapter().camera_clients(), made

  def test_two_road_cameras(self):
    # main is the narrow road camera and extra the wide one, as both modelds pair them; conflating, connected
    got, made = self.clients({NARROW, WIDE, VisionStreamType.VISION_STREAM_CABIN}, connects_after=2)
    self.assertEqual([c.stream for c in got], [NARROW, WIDE])
    self.assertEqual(len(made), 2)
    for client in made:
      self.assertEqual(client.name, 'camerad')
      self.assertTrue(client.conflate)
      self.assertEqual(client.tries, 3)

  def test_one_road_camera(self):
    # without a narrow stream modeld drives on the wide camera alone, as main and extra both
    got, made = self.clients({WIDE})
    self.assertEqual(len(made), 1)
    self.assertIs(got[0], got[1])
    self.assertEqual(got[0].stream, WIDE)


if __name__ == '__main__':
  unittest.main()
