import json
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth.camera import DISPLAY_SECONDS, OnroadSender
from bluepilot.system.bluetooth.onroad_frame import Held, OnroadSource, Trip, message
from bluepilot.system.bluetooth.tests.test_onroad_frame import FakeChannel, drive, video
from bluepilot.ui.radar_tracks import MAX_AGE_NS, MAX_SCAN_POINTS, diagnostic_scan
from openpilot.cereal import messaging


class TestRadarFrames(unittest.TestCase):
  def setUp(self):
    self.latest, self.held = drive(), Held()
    self.model = messaging.new_message("modelV2", valid=True)
    self.model.modelV2 = self.latest["modelV2"]
    self.scan = messaging.new_message("radarTracks", valid=True)
    self.scan.logMonoTime = self.model.logMonoTime
    points = self.scan.radarTracks.init("points", 4)
    for i, (d, y) in enumerate(((40., .5), (40., 3.5), (40., -3.5), (55., -3.5))):
      points[i].trackId, points[i].dRel, points[i].yRel = i, d, y

  def frame(self):
    return json.loads(json.dumps(message(self.latest, Trip(), held=self.held), allow_nan=False))["frame"]

  def debug_frame(self):
    return message(self.latest, Trip(), held=self.held, radar_debug=True)["frame"]

  def test_debug_includes_selected_leads_and_distant_or_wide_tracks(self):
    scan = messaging.new_message("radarTracks", valid=True)
    scan.logMonoTime = self.model.logMonoTime
    points = scan.radarTracks.init("points", 36)
    for i, point in enumerate(points):
      point.trackId, point.dRel, point.yRel = i, i + 5, 1.
    points[0].dRel, points[1].yRel, points[2].dRel = 190., -20., .25
    radar = messaging.new_message("radarState").radarState
    for i, lead in enumerate((radar.leadOne, radar.leadTwo)):
      lead.present, lead.radar, lead.radarTrackId = True, True, i + 5
      lead.dRel, lead.yRel = points[i + 5].dRel, points[i + 5].yRel
    self.latest["radarState"] = radar
    self.held.remember(self.latest, scan)
    self.held.remember(self.latest, self.model)
    normal = self.frame()
    self.assertNotIn("radarScan", normal)
    self.assertEqual(len(normal["radarTracks"]), 24)
    debug = json.loads(json.dumps(self.debug_frame(), allow_nan=False))
    self.assertEqual(debug.pop("radarScan"), [[p.dRel, -p.yRel] for p in points])
    self.assertEqual(debug, normal)

  def test_empty_unavailable_and_corrupt_scans_are_distinct(self):
    scan = messaging.new_message("radarTracks", valid=True).radarTracks
    self.assertEqual(diagnostic_scan(scan), [])
    scan.errors.radarFault = True
    self.assertIsNone(diagnostic_scan(scan))
    scan.errors.radarFault = False
    scan.init("points", MAX_SCAN_POINTS + 1)
    self.assertIsNone(diagnostic_scan(scan))
    self.scan.radarTracks.points[1].yRel = float("nan")
    self.assertIsNone(diagnostic_scan(self.scan.radarTracks))

  def test_debug_requests_expire_and_never_acknowledge_the_picture(self):
    channel = FakeChannel()
    source = OnroadSource(("modelV2", "radarTracks"))
    source.latest = self.latest
    source.held.remember(source.latest, self.scan)
    source.held.remember(source.latest, self.model)
    sender = OnroadSender(channel, source)
    with patch.object(source, "poll", return_value=1), patch("time.monotonic", return_value=42.) as clock:
      def send():
        sender.tick(video(0))
        return channel.sent[-1]["frame"]

      self.assertNotIn("radarScan", send())
      channel.incoming.append("radar:all")
      self.assertFalse(sender.presenting(42.))
      self.assertIn("radarScan", send())
      clock.return_value += DISPLAY_SECONDS
      self.assertNotIn("radarScan", send())
      channel.incoming.extend(["radar:all", "hidden"])
      self.assertFalse(sender.presenting(clock.return_value))
      self.assertNotIn("radarScan", send())

  def test_optional_returns_leave_leads_and_all_existing_fields_alone(self):
    before = self.frame()
    self.assertNotIn("radarTracks", before)
    self.held.remember(self.latest, self.scan)
    self.held.remember(self.latest, self.model)
    after = self.frame()
    self.assertEqual(after.pop("radarTracks"), [[40., -3.5], [40., 3.5], [55., 3.5]])
    self.assertEqual(after, before)

  def test_second_lead_hidden_by_range_still_has_a_ring_in_another_lane(self):
    self.held.remember(self.latest, self.scan)
    self.held.remember(self.latest, self.model)
    radar = messaging.new_message("radarState").radarState
    for i, lead in enumerate((radar.leadOne, radar.leadTwo)):
      lead.present, lead.radar, lead.radarTrackId = True, True, i
      lead.dRel, lead.yRel = 40., self.scan.radarTracks.points[i].yRel
    self.latest["radarState"] = radar
    frame = self.frame()
    self.assertEqual(len(frame["leads"]), 1)
    self.assertIn([40., -3.5], frame["radarTracks"])

  def test_recorded_clock_and_invalid_scan(self):
    self.held.remember(self.latest, self.model)
    self.held.remember(self.latest, self.scan)
    self.model.logMonoTime += MAX_AGE_NS + 1
    self.held.remember(self.latest, self.model)
    self.assertNotIn("radarTracks", self.frame())
    self.assertNotIn("radarScan", self.debug_frame())
    self.scan.logMonoTime = self.model.logMonoTime
    self.scan.valid = False
    self.held.remember(self.latest, self.scan)
    self.assertNotIn("radarTracks", self.frame())
    self.assertNotIn("radarScan", self.debug_frame())

  def test_live_scan_expires_even_if_model_stops(self):
    source = OnroadSource(("modelV2", "radarTracks"))
    source.latest = self.latest
    source._socks = {"modelV2": object(), "radarTracks": object()}
    with (patch.object(source._messaging, "recv_one_or_none", side_effect=[self.model, self.scan]),
          patch("time.monotonic", return_value=10.) as clock, patch.object(source, "_refresh_settings")):
      source.poll()
      self.assertIn("radarTracks", source.message()["frame"])
      clock.return_value += .26
      self.assertNotIn("radarScan", source.message(radar_debug=True)["frame"])
      self.assertNotIn("radarTracks", source.message()["frame"])
