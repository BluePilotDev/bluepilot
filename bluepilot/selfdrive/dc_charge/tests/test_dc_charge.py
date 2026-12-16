import math
import unittest
from types import SimpleNamespace
from unittest import mock

from openpilot.bluepilot.selfdrive.dc_charge import can_signals, dc_charged, dids, gate, session
from openpilot.selfdrive.ui.bp.lib.vehicle_support import dc_charge_supported
from openpilot.bluepilot.selfdrive.dc_charge.session import CanEndRules, ChargeState, EndRules, Trigger, decode_watch_frame, limit_of


def charging_row(**kw) -> dict:
  row = {"dcStatus": "CHARGING", "evseType": "HIGH_LEVEL_DC", "gear": "PARK", "packVoltage": 400.0, "packCurrent": -400.0,
         "socDisplayed": 40.0, "energyKwh": 52.0, "currentRequested": 500.0, "stationMaxCurrent": 500.0, "pinTemp1": 45.0,
         "pinTemp3": 44.0, "packTempMin": 26.0, "packTempMax": 30.0}
  row.update(kw)
  return row


class TestDids(unittest.TestCase):
  def sig(self, name: str) -> dids.Signal:
    return next(s for d in dids.POLL for s in d.signals if s.name == name)

  def test_offset_and_scale(self):
    self.assertEqual(dids.decode(self.sig("pinTemp1"), bytes([0x36])), 14)          # 54 - 40
    self.assertEqual(dids.decode(self.sig("socDisplayed"), bytes([0x51])), 40.5)
    self.assertEqual(dids.decode(self.sig("packVoltage"), (40123).to_bytes(2, "big")), 401.23)

  def test_signed_current(self):
    self.assertEqual(dids.decode(self.sig("packCurrent"), (65536 - 4000).to_bytes(2, "big")), -400.0)

  def test_not_available_and_short(self):
    self.assertIsNone(dids.decode(self.sig("stationMaxCurrent"), b"\xff\xff"))
    self.assertIsNone(dids.decode(self.sig("packVoltage"), b"\x01"))

  def test_enum_names(self):
    self.assertEqual(dids.decode(self.sig("dcStatus"), bytes([5])), "CHARGING")
    self.assertEqual(dids.decode(self.sig("gear"), bytes([70])), "PARK")
    self.assertEqual(dids.decode(self.sig("evseType"), bytes([99])), "UNKNOWN_99")

  def test_pack_temps_from_one_did(self):
    d = next(d for d in dids.POLL if d.did == 0x4808)
    values = {s.name: dids.decode(s, bytes([80, 74, 6, 77])) for s in d.signals}
    self.assertEqual(values, {"packTempMax": 30, "packTempMin": 24, "packTempAvg": 27})

  def test_every_module_has_a_response_address(self):
    self.assertTrue(all(d.tx in dids.MODULES for d in dids.POLL))


class TestWatch(unittest.TestCase):
  def test_decode_watch_frames(self):
    self.assertEqual(decode_watch_frame(0x440, bytes([0x80])), ("disp", 8))
    self.assertEqual(decode_watch_frame(0x368, bytes([0, 0, 0, 0, 0, 0, 0x08])), ("plug", 1))
    self.assertEqual(decode_watch_frame(0x449, bytes([0, 0, 0xFF, 0xFC])), ("dc_asked", False))
    self.assertEqual(decode_watch_frame(0x449, bytes([0, 0, 0x4E, 0x20])), ("dc_asked", True))
    self.assertIsNone(decode_watch_frame(0x123, bytes(8)))

  def test_plug_and_dc_request_start(self):
    t = Trigger()
    self.assertIsNone(t.step(0, True, 0, 1, True))
    self.assertEqual(t.step(3, True, 0, 1, True), "plug")

  def test_ac_charger_does_not_start(self):
    t = Trigger()
    for i in range(10):
      self.assertIsNone(t.step(i * 3, True, session.AC_DISP, 1, False))

  def test_dc_status_fallback_after_arm_time(self):
    t = Trigger()
    self.assertIsNone(t.step(0, True, 8, None, None))
    self.assertEqual(t.step(session.ARM_S, True, 8, None, None), "dc")

  def test_not_parked_never_starts(self):
    t = Trigger()
    for i in range(5):
      self.assertIsNone(t.step(i * 10, False, 8, 1, True))

  def test_one_charge_one_session(self):
    t = Trigger()
    t.session_done()
    for i in range(5):
      self.assertIsNone(t.step(i * 10, True, 8, 1, True))
    t.step(60, True, 0, 0, False)             # plug out: re-armed
    self.assertIsNone(t.step(63, True, 0, 1, True))
    self.assertEqual(t.step(66, True, 0, 1, True), "plug")


class TestEndRules(unittest.TestCase):
  def test_gear_out_of_park_ends_at_once(self):
    self.assertEqual(EndRules("plug").step(charging_row(gear="DRIVE"), set(), 10, 10), "gear DRIVE")

  def test_plug_out_after_6_s(self):
    r = EndRules("plug")
    r.step(charging_row(), set(), 0, 0)
    reasons = [r.step(charging_row(evseType="NONE"), set(), t, t) for t in (2, 4, 6, 8)]
    self.assertEqual(reasons, [None, None, None, "plug out"])

  def test_plug_out_waits_longer_before_the_charger_type_is_known(self):
    r = EndRules("plug")
    reasons = [r.step(charging_row(evseType="NONE"), set(), t, t) for t in range(0, 14, 2)]
    self.assertEqual(reasons[-2:], [None, "plug out"])

  def test_ac_charger(self):
    r = EndRules("plug")
    reasons = [r.step(charging_row(evseType="LEVEL_2"), set(), t, t) for t in (0, 2, 4, 6)]
    self.assertEqual(reasons[-1], "AC charger (LEVEL_2)")

  def test_failed_status_read_is_not_idle(self):
    r = EndRules("dc")
    for t in range(0, 200, 2):
      self.assertIsNone(r.step(charging_row(dcStatus=None), {"dcStatus"}, t, t))

  def test_failed_status_read_keeps_the_idle_time(self):
    r = EndRules("dc")
    reasons = [r.step(charging_row(dcStatus="DONE"), set(), t, t) for t in range(0, 40, 2)]
    reasons += [r.step(charging_row(dcStatus=None), {"dcStatus"}, t, t) for t in range(40, 62, 2)]
    self.assertEqual(reasons[-1], "DC status None for 60 s")

  def test_idle_60_s(self):
    r = EndRules("dc")
    reasons = [r.step(charging_row(dcStatus="DONE"), set(), t, t) for t in range(0, 62, 2)]
    self.assertIsNone(reasons[-2])
    self.assertEqual(reasons[-1], "DC status DONE for 60 s")

  def test_silent_module(self):
    r = EndRules("dc")
    reasons = [r.step({}, {"evseType", "dcStatus"}, t, t) for t in range(0, 18, 2)]
    self.assertEqual(reasons[-1], "charge module silent")

  def test_rules_do_not_depend_on_the_poll_rate(self):
    for dt in (1, 2, 5):
      r = EndRules("dc")
      reasons = [r.step(charging_row(dcStatus="DONE"), set(), t, t) for t in range(0, 61, dt)]
      self.assertEqual(reasons[-1], "DC status DONE for 60 s")


class TestLimit(unittest.TestCase):
  def test_limits(self):
    self.assertEqual(limit_of(charging_row()), "full")
    self.assertEqual(limit_of(charging_row(currentRequested=350.0, stationMaxCurrent=350.0)), "station")
    self.assertEqual(limit_of(charging_row(currentRequested=400.0, packCurrent=-200.0)), "station")
    self.assertEqual(limit_of(charging_row(currentRequested=300.0, packCurrent=-300.0, pinTemp1=80.0)), "pins")
    self.assertEqual(limit_of(charging_row(currentRequested=300.0, packCurrent=-300.0, packTempMax=45.0)), "packHot")
    self.assertEqual(limit_of(charging_row(currentRequested=200.0, packCurrent=-200.0, packTempMin=10.0)), "packCold")
    self.assertEqual(limit_of(charging_row(currentRequested=290.0, packCurrent=-290.0, socDisplayed=70.0)), "socCurve")
    self.assertEqual(limit_of(charging_row(packCurrent=-5.0)), "unknown")

  def test_every_limit_is_a_message_value(self):
    from openpilot.cereal import custom
    names = set(custom.DcChargeBP.Limit.schema.enumerants)
    rows = (charging_row(), charging_row(currentRequested=350.0, stationMaxCurrent=350.0), charging_row(packCurrent=-5.0),
            charging_row(currentRequested=300.0, packCurrent=-300.0, pinTemp1=80.0))
    self.assertTrue({limit_of(r) for r in rows} <= names)


class TestChargeState(unittest.TestCase):
  def run_session(self, n: int = 120) -> ChargeState:
    st = ChargeState(0.0)
    for i in range(n):
      st.update(charging_row(packCurrent=-min(500.0, 20 + i * 10), socDisplayed=20 + i * 0.25, energyKwh=26 + i * 0.33), i * 2.0)
    return st

  def test_energy_and_power(self):
    st = self.run_session()
    self.assertAlmostEqual(st.row["powerKw"], 200.0)
    energy, avg = st.energy_added(), st.avg_kw()
    assert energy is not None and avg is not None
    self.assertGreater(energy, 5)
    self.assertLess(avg, st.mm["powerKw"][1])
    self.assertEqual(st.mm["socDisplayed"][0], 20.0)

  def test_eta_to_80(self):
    eta = self.run_session().eta_min()
    assert eta is not None
    self.assertTrue(0 < eta < 240)

  def test_no_eta_above_target_or_without_power(self):
    st = ChargeState(0.0)
    st.update(charging_row(socDisplayed=85.0), 0.0)
    self.assertIsNone(st.eta_min())
    st.update(charging_row(packCurrent=0.0), 2.0)
    self.assertIsNone(st.eta_min())

  def test_new_limit_needs_two_polls(self):
    st = ChargeState(0.0)
    st.update(charging_row(), 0.0)
    self.assertEqual(st.limit, "full")
    st.update(charging_row(currentRequested=300.0, packCurrent=-300.0, pinTemp1=80.0), 2.0)
    self.assertEqual(st.limit, "full")
    st.update(charging_row(currentRequested=300.0, packCurrent=-300.0, pinTemp1=80.0), 4.0)
    self.assertEqual(st.limit, "pins")

  def test_history_is_bounded(self):
    st = self.run_session(1500)
    self.assertLessEqual(len(st.hist), session.HIST_MAX)

  def test_message(self):
    st = self.run_session()
    msg = dc_charged.to_message(st, 241.0, hold_offroad=True).dcChargeBP
    self.assertTrue(msg.active and msg.holdOffroad)
    self.assertEqual(str(msg.limit), "full")
    self.assertEqual(len(msg.history), len(st.hist))
    self.assertEqual((msg.history[-1].powerKw, str(msg.history[-1].limit)), (200.0, "full"))
    self.assertTrue(math.isnan(msg.heaterKw))
    self.assertAlmostEqual(msg.powerKw, 200.0)
    end = dc_charged.to_message(None, 0.0).dcChargeBP
    self.assertFalse(end.active or end.holdOffroad)

  def test_every_float_field_is_filled_or_nan(self):
    from openpilot.bluepilot.selfdrive.dc_charge.message import FLOAT_FIELDS
    st = self.run_session()
    values = {**st.row, **st.summary(241.0)}
    msg = dc_charged.to_message(st, 241.0).dcChargeBP
    for name in FLOAT_FIELDS:
      v = getattr(msg, name)
      self.assertTrue(math.isnan(v) if values.get(name) is None else abs(v - values[name]) < 1e-3, name)


class TestCanSignals(unittest.TestCase):
  # a 0x444 frame from a 2022 Lightning (extended range): 24 / 26 C modules, cells 3954.5 / 3966 mV
  CELLS = bytes.fromhex("a840423dca3df800")

  def test_motorola_matches_the_module_voltage_signal(self):
    self.assertEqual(can_signals.motorola(self.CELLS, 30, 13), 3954)     # LT_BattTrac_ModU_Min 30|13@0+, mV

  def test_cells_frame(self):
    cv = can_signals.CanValues()
    cv.feed(0x444, self.CELLS, 0)
    self.assertEqual(cv.row(), {"packTempMin": 24, "packTempMax": 26, "cellMvMin": 3954.5, "cellMvMax": 3966.0})

  def test_signals_and_status(self):
    cv = can_signals.CanValues()
    volts = bytearray(8)
    raw = 758                                  # 379.0 V at 0.5 V, BattTrac_U_Actl 17|10@0+: bits 17..16 then 31..24
    volts[2] = raw >> 8
    volts[3] = raw & 0xFF
    cv.feed(0x07A, bytes(volts), 0)
    cv.feed(0x440, bytes([0x80]), 0)
    cv.feed(0x444, self.CELLS, 2)                # another bus: ignored
    self.assertEqual(cv.row(), {"packVoltage": 379.0, "dcStatus": "CHARGING"})

  def test_signed_current(self):
    dat = bytearray(8)
    raw = (1 << 14) - 4000                     # -400.0 A: 14 bits from bit 4 of byte 0 down through byte 1
    dat[0] = (raw >> 9) & 0x1F
    dat[1] = (raw >> 1) & 0xFF
    dat[2] = (raw & 1) << 7
    self.assertEqual(can_signals.motorola(bytes(dat), 4, 14, signed=True), -4000)

  def test_can_end_rules(self):
    r = CanEndRules()
    self.assertEqual([r.step(False, "park", 1, "CHARGING", t, t) for t in (0, 10, 20, 30)][-1], "truck off")
    self.assertEqual(CanEndRules().step(True, "drive", 1, "CHARGING", 0, 0), "gear drive")
    r = CanEndRules()
    self.assertEqual([r.step(True, "park", 0, "CHARGING", t, t) for t in (0, 2, 4, 6)][-1], "plug out")
    r = CanEndRules()
    reasons = [r.step(True, "park", 1, "DISPLAY_0", t, t) for t in range(0, 62, 2)]
    self.assertEqual(reasons[-1], "DC status DISPLAY_0 for 60 s")
    self.assertIsNone(CanEndRules().step(True, "park", None, None, 10, 10))

  def test_offroad_for_a_few_s_is_not_truck_off(self):
    r = CanEndRules()       # after an OBD session the device needs a few s to go onroad again
    self.assertIsNone(r.step(False, None, 1, "CHARGING", 0, 0))
    self.assertIsNone(r.step(False, None, 1, "CHARGING", 10, 10))
    self.assertIsNone(r.step(True, "park", 1, "CHARGING", 12, 12))

  def test_message_says_whether_obd_answered(self):
    st = ChargeState(0.0)
    st.update({"packVoltage": 400.0, "packCurrent": -300.0, "cellMvMin": 3950.0, "cellMvMax": 3963.0}, 2.0)
    msg = dc_charged.to_message(st, 3.0).dcChargeBP
    self.assertFalse(msg.obd)
    self.assertEqual(msg.cellMvMax, 3963.0)
    st.obd = True
    self.assertTrue(dc_charged.to_message(st, 3.0).dcChargeBP.obd)


class FakeIsoTp:
  def __init__(self, replies):
    self.replies, self.sent = list(replies), []

  def send(self, dat):
    self.sent.append(dat)

  def recv(self, timeout):
    return (self.replies.pop(0) if self.replies else None), False


class TestReadDid(unittest.TestCase):
  def test_skips_a_reply_for_another_tester(self):
    iso = FakeIsoTp([bytes([0x62, 0x48, 0x51, 0x03]), bytes([0x62, 0x48, 0x97, 0x36])])
    self.assertEqual(dc_charged.read_did(iso, 0x4897), bytes([0x36]))
    self.assertEqual(iso.sent, [bytes([0x22, 0x48, 0x97])])

  def test_response_pending_then_answer(self):
    iso = FakeIsoTp([bytes([0x7F, 0x22, 0x78]), bytes([0x62, 0x48, 0x97, 0x36])])
    self.assertEqual(dc_charged.read_did(iso, 0x4897), bytes([0x36]))

  def test_negative_response(self):
    from opendbc.car.uds import NegativeResponseError
    with self.assertRaises(NegativeResponseError):
      dc_charged.read_did(FakeIsoTp([bytes([0x7F, 0x22, 0x31])]), 0x4897)


class TestGate(unittest.TestCase):
  def test_supported_cars(self):
    self.assertTrue(dc_charge_supported(None))
    self.assertTrue(dc_charge_supported(SimpleNamespace(carFingerprint="")))
    self.assertTrue(dc_charge_supported(SimpleNamespace(carFingerprint="FORD_F_150_LIGHTNING_MK1")))
    self.assertFalse(dc_charge_supported(SimpleNamespace(carFingerprint="FORD_MUSTANG_MACH_E_MK1")))

  def test_should_run_follows_the_setting(self):
    params = mock.Mock()
    for value, mode, runs in ((0, gate.MODE_OFF, False), (1, gate.MODE_CAN, True), (2, gate.MODE_OBD, True),
                              (7, gate.MODE_OFF, False), (None, gate.MODE_OFF, False)):
      params.get.return_value = value
      self.assertEqual(gate.mode(params), mode)
      self.assertEqual(gate.should_run(False, params, None), runs)


if __name__ == "__main__":
  unittest.main()
