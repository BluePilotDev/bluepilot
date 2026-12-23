import json
import time
import unittest
from unittest.mock import patch

from openpilot.cereal import messaging
from bluepilot.system.bluetooth import can_discovery as discovery


class Vehicle:
  def __init__(self):
    self.messages = {}
    self.valid = dict.fromkeys(discovery.STATE, True)
    self.alive = self.valid.copy()
    self.seen = self.valid.copy()
    self.update(0)
    for service in discovery.STATE:
      self.messages[service] = getattr(messaging.new_message(service, valid=True), service)
    self["carState"].gearShifter = "park"
    self["carState"].standstill = True
    self["carState"].canValid = True

  def __getitem__(self, name):
    return self.messages[name]

  def update(self, _):
    self.logMonoTime = dict.fromkeys(discovery.STATE, time.monotonic_ns())


class TestCanDiscovery(unittest.TestCase):
  def test_park_requires_all_fresh_sources(self):
    sm = Vehicle()
    now = time.monotonic_ns()
    self.assertIsNone(discovery.refusal(sm, now))
    for topic in discovery.STATE:
      for values, invalid in [(sm.valid, False), (sm.alive, False), (sm.seen, False),
                              (sm.logMonoTime, now - discovery.MAX_AGE_NS), (sm.logMonoTime, now + 1)]:
        with patch.dict(values, {topic: invalid}):
          self.assertEqual(discovery.refusal(sm, now), "stale")

  def test_stationary_and_assist_gates_are_independent(self):
    for path, value in [
      ("carState.gearShifter", "drive"), ("carState.gearShifter", "unknown"), ("carState.standstill", False),
      ("carState.vEgo", -.1), ("carState.vEgoRaw", .1), ("carState.vEgo", float("nan")), ("carState.canValid", False),
      ("carState.canTimeout", True), ("carState.cruiseState.enabled", True), ("carControl.enabled", True),
      ("carControl.latActive", True), ("carControl.longActive", True), ("selfdriveState.enabled", True), ("selfdriveState.active", True),
      ("selfdriveStateSP.mads.active", True), ("selfdriveStateSP.mads.enabled", True), ("selfdriveStateSP.mads.state", "paused"),
    ]:
      sm = Vehicle()
      topic, *nested, attr = path.split(".")
      target = sm[topic]
      for name in nested:
        target = getattr(target, name)
      setattr(target, attr, value)
      self.assertIsNotNone(discovery.refusal(sm, time.monotonic_ns()), path)

  def setUp(self):
    self.allowed = True
    self.service = discovery.Discovery(lambda: self.allowed)
    self.sm = Vehicle()
    self.enterContext(patch.object(messaging, "SubMaster", return_value=self.sm))
    self.sub = self.enterContext(patch.object(messaging, "sub_sock"))
    self.enterContext(patch.object(messaging, "recv_one_or_none", return_value=None))

  def tearDown(self):
    worker = self.service.capture
    self.service.close()
    if worker:
      worker.thread.join(1)
      self.assertFalse(worker.thread.is_alive())

  def call(self, operation, argument=23):
    return json.loads(self.service.command(operation, argument))

  def ready(self):
    self.assertEqual(self.call(discovery.PREPARE)["phase"], "checking")
    for _ in range(50):
      if self.call(discovery.POLL).get("phase") == "ready":
        return self.service.capture
      time.sleep(.01)
    self.fail("Did not reach ready")

  def test_dbc_pages_only_for_completed_evidence_and_each_page_requires_permission(self):
    capture = self.ready()
    failure = discovery.dbc_lookup.failure
    with patch.object(capture.definitions, "page", return_value=b"ok") as page:
      self.assertEqual(self.service.definitions(23, 0), failure(23, 0))
      self.assertEqual(self.service.definitions(24, 0), failure(24, 0))
      page.assert_not_called()
      result = {"phase": "done", "matches": [[1, 0x456, 3, 18, 1]], "pulses": [[0, 0x321, 2, 13, 0]]}
      with patch.object(capture, "poll", return_value=result), patch.object(discovery.dbc_brand, "current", return_value="ford"):
        self.assertEqual(self.service.definitions(23, 0), b"ok")
        page.assert_called_once_with(23, 0, "ford", frozenset({(0x456, 3), (0x321, 2)}))
        self.allowed = False
        self.assertEqual(self.service.definitions(23, 484), failure(23, 484))
        self.assertEqual(page.call_count, 1)
    capture.thread.join(1)

  def test_no_capture_without_authorization_or_explicit_start(self):
    self.allowed = False
    self.assertEqual(self.call(discovery.PREPARE)["error"], "disabled")
    self.allowed = True
    worker = self.ready()
    self.sub.assert_not_called()
    self.assertEqual(self.call(discovery.PREPARE, 24)["error"], "busy")
    self.assertEqual(self.call(discovery.BEGIN, 48)["error"], "expired")
    self.call(discovery.STOP, 24)
    self.assertFalse(worker.stop.is_set())
    self.assertEqual(self.call(discovery.BEGIN, 47)["phase"], "starting")
    self.assertEqual(self.call(discovery.BEGIN, 47)["error"], "not_ready")
    worker.thread.join(1)
    self.sub.assert_called_once_with("can", conflate=False)
    self.assertEqual(self.call(discovery.POLL)["error"], "can_gap")

  def test_motion_revocation_lease_loss_and_close_stop_the_worker(self):
    for cause in ("motion", "authorization", "lease", "close"):
      self.allowed = True
      self.sm["carState"].standstill = True
      worker = self.ready()
      if cause == "motion":
        self.sm["carState"].standstill = False
      elif cause == "authorization":
        self.allowed = False
      elif cause == "lease":
        worker.deadline = time.monotonic() - 1
      else:
        self.service.close()
      worker.thread.join(1)
      self.assertFalse(worker.thread.is_alive(), cause)
      expected = {"motion": "park", "authorization": "disabled", "lease": "expired", "close": "expired"}
      self.assertEqual(self.call(discovery.POLL)["error"], expected[cause])

  def test_stale_worker_cannot_show_old_status(self):
    worker = discovery.Capture(1, lambda: True)
    worker.state = (time.monotonic() - 1, {"phase": "ready"})
    self.assertEqual(worker.poll(), {"error": "expired"})

  def test_unused_session_expires_before_there_is_too_little_time_to_finish(self):
    with patch.object(discovery, "PREPARE_SECONDS", 0):
      self.call(discovery.PREPARE)
      worker = self.service.capture
      if worker is None:
        self.fail("Expected a worker")
      worker.thread.join(1)
    self.assertEqual(self.call(discovery.POLL)["error"], "expired")
    self.sub.assert_not_called()
