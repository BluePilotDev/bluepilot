import json
import unittest
from unittest.mock import patch

from bluepilot.system.bluetooth.onroad_frame import Held, OnroadSource, Trip, message
from bluepilot.system.bluetooth.tests.test_onroad_frame import drive
from bluepilot.ui.radar_tracks import MAX_AGE_NS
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
    self.scan.logMonoTime = self.model.logMonoTime
    self.scan.valid = False
    self.held.remember(self.latest, self.scan)
    self.assertNotIn("radarTracks", self.frame())

  def test_live_scan_expires_even_if_model_stops(self):
    source = OnroadSource(("modelV2", "radarTracks"))
    source.latest = self.latest
    source._socks = {"modelV2": object(), "radarTracks": object()}
    with (patch.object(source._messaging, "recv_one_or_none", side_effect=[self.model, self.scan]),
          patch("time.monotonic", return_value=10.) as clock, patch.object(source, "_refresh_settings")):
      source.poll()
      self.assertIn("radarTracks", source.message()["frame"])
      clock.return_value += .26
      self.assertNotIn("radarTracks", source.message()["frame"])
