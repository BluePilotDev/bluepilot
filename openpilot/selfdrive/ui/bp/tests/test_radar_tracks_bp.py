import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np

from openpilot.cereal import messaging
from openpilot.bluepilot.ui.radar_tracks import MAX_AGE_NS, MAX_TRACKS, extra_tracks
from openpilot.selfdrive.ui.bp.onroad import radar_tracks_bp as overlay
from openpilot.selfdrive.ui.bp.onroad.rendered_world import RenderedWorld


def scan(*positions):
  event = messaging.new_message("radarTracks", valid=True)
  points = event.radarTracks.init("points", len(positions))
  for point, (i, d, y) in zip(points, positions, strict=True):
    point.trackId, point.dRel, point.yRel = i, d, y
  return event.radarTracks


class TestRadarTracks(unittest.TestCase):
  def test_selected_tracks_and_duplicate_ids_are_excluded_but_same_range_neighbors_remain(self):
    radar = messaging.new_message("radarState").radarState
    for i, lead in enumerate((radar.leadOne, radar.leadTwo)):
      lead.present, lead.radar, lead.radarTrackId, lead.dRel = True, True, i, 30. + i * 20.
    data = scan((0, 32., 0.), (1, 53., 0.), (2, 30., 3.5), (3, 30., -3.5), (2, 33., 3.6))
    self.assertEqual(extra_tracks(data, radar), [(30., -3.5), (30., 3.5)])
    radar.leadOne.radarTrackId = -1
    data.points[0].dRel = 30.
    self.assertEqual(extra_tracks(data, radar), [(30., -3.5), (30., 3.5)])

  def test_invalid_points_faults_and_overflow(self):
    data = scan((1, float("nan"), 0.), (2, 5., float("inf")), (3, -2., 0.), (4, 151., 0.), (5, 24., 13.), (6, 25., 0.))
    data.points[5].vRel = float("nan")
    self.assertEqual(extra_tracks(data, None), [])
    data = scan(*[(i, float(i), .5) for i in range(60, 2, -1)])
    self.assertEqual(extra_tracks(data, None), [(float(i), -.5) for i in range(3, 3 + MAX_TRACKS)])
    for key in ("radarFault", "canError", "wrongConfig", "radarUnavailableTemporary"):
      setattr(data.errors, key, True)
      self.assertEqual(extra_tracks(data, None), [])
      setattr(data.errors, key, False)

  def setUp(self):
    self.state = MagicMock()
    sm = self.state.sm
    sm.valid = {"radarState": False, "modelV2": True, "radarTracks": True}
    sm.recv_time = {"radarTracks": 100., "modelV2": 100.}
    sm.logMonoTime = {"radarTracks": 1, "modelV2": 1}
    sm.__getitem__.return_value = scan((0, 30., 3.), (1, 30., -3.))

  @patch.object(overlay.time, "monotonic", return_value=100.1)
  def test_stale_unavailable_and_previous_drive(self, _clock):
    sm = self.state.sm
    self.assertEqual(len(overlay.current_tracks(self.state)), 2)
    sm.recv_time["radarTracks"] = 99.
    self.assertFalse(overlay.current_tracks(self.state))
    sm.recv_time["radarTracks"] = 100.
    sm.logMonoTime["modelV2"] += MAX_AGE_NS + 1
    self.assertFalse(overlay.current_tracks(self.state))
    sm.logMonoTime["modelV2"] = 1
    sm.valid["radarTracks"] = False
    self.assertFalse(overlay.current_tracks(self.state))
    sm.valid["radarTracks"] = True
    self.state.received_since_started.return_value = False
    self.assertFalse(overlay.current_tracks(self.state))

  @patch.object(overlay.time, "monotonic", return_value=100.1)
  @patch.object(overlay.rl, "draw_ring")
  def test_camera_widget_offset_and_rendered_road(self, ring, _clock):
    renderer = SimpleNamespace(_rect=overlay.rl.Rectangle(20, 10, 600, 300), _camera_offset=0., _path_offset_z=1.,
                               _path=SimpleNamespace(raw_points=np.array([[0., 0., 0.], [100., 0., 0.]])),
                               _car_space_transform=np.array([[300., 500., 0.], [140., 0., 300.], [1., 0., 0.]]))
    for local, expected in ((False, [250., 350.]), (True, [270., 370.])):
      ring.reset_mock()
      overlay.draw_tracks(renderer, self.state, local=local)
      self.assertEqual([call.args[0].x for call in ring.call_args_list[::2]], expected)
    ring.reset_mock()
    overlay.draw_tracks(renderer, self.state, world=RenderedWorld)
    self.assertEqual(ring.call_count, 4)
    self.assertLess(ring.call_args_list[0].args[0].x, 320.)
    self.assertGreater(ring.call_args_list[2].args[0].x, 320.)
