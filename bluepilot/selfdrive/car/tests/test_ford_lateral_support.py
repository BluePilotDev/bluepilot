import tempfile
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from opendbc.bluepilot_lateral.core import strategy
from opendbc.bluepilot_lateral.core.values_ext import FordSafetyFlagsSP
from opendbc.bluepilot_lateral.tests.harness import ford_fw_entries
from opendbc.bluepilot_lateral.host_types import LateralController, LateralStatus, SupportLevel
from opendbc.bluepilot_lateral.params.manifest import SETTINGS
from opendbc.bluepilot_lateral.tests import harness
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.ford.values import CAR
from opendbc.sunnypilot.car.interfaces import setup_interfaces

from openpilot.bluepilot.selfdrive.car import ford_lateral_support as support
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params

F150 = ("ML3V-14D003-BD", "ML34-14D007-EDL")
UNKNOWN = ("ZZ9V-14D003-AA", "ZZ94-14D007-AAA")


def _ci(parts=None, vin="TESTVIN0000000003", active=True):
  """A Ford as card holds it after get_car, with "Database Tuning" on: the start-up read in carFw, the library's
  verdict in status() (firmware control on a row, BluePilot's own lateral without one; active False: "Disable BP Lateral
  Control"). parts: strategy, data file and, where given, calibration."""
  CP = structs.CarParams(carFingerprint="FORD_F_150_MK14", carVin=vin)
  CP.fingerprintSource = structs.CarParams.FingerprintSource.fw
  dids = (strategy.DID_STRATEGY, strategy.DID_DATA_FILE, strategy.DID_CALIBRATION)
  answers = {} if parts is None else {did: part.encode() for did, part in zip(dids, parts, strict=False)}
  CP.carFw = ford_fw_entries(answers)
  match = strategy.match_car(CP)
  controller = LateralController.stock if not active else \
               LateralController.firmware if match.level in (SupportLevel.curvature, SupportLevel.full) else LateralController.classic
  status = LateralStatus(active=active, controller=int(controller), supportLevel=int(match.level), supportReason=match.reason)
  return SimpleNamespace(CP=CP, CC=SimpleNamespace(bp=SimpleNamespace(status=lambda: status)))


FIRMWARE = [{"FordPrefFirmwareLateral": "1"}]


def _real_ci(module, params_list=FIRMWARE):
  """The real Ford car interface as card holds it when it calls record_start: built by get_car's own
  steps, no steering frame yet. module: the strategy and data file answered (None: no answer), or a dict of data
  identifier -> answer. params_list: the startup settings (firmware control on)."""
  CP = harness.car_params(CAR.FORD_F_150_MK14, None if isinstance(module, dict) else module)
  if isinstance(module, dict):
    CP.carFw = ford_fw_entries(module)
  CP.carVin = "TESTVIN0000000003"
  CI = interfaces[CAR.FORD_F_150_MK14]
  CP_SP = CI.get_non_essential_params_sp(CP, CAR.FORD_F_150_MK14)
  setup_interfaces(CI, CP, CP_SP, params_list)
  return CI(CP, CP_SP)


class TestStartRecordWithTheCarInterface(OpenpilotTestCase):
  """record_start as card calls it: once, before any steering frame, with the library's own status."""

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)

  def test_a_row_reads_its_level_before_the_first_frame(self):
    support.record_start(_real_ci(harness.F150_2021), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["active"], stored["level"], stored["reason"]), (True, SupportLevel.full, strategy.MATCHED))
    value, text = support.support_row(stored)
    self.assertEqual(value, "Full")
    self.assertIn("Steers by curvature and path angle.", text)  # the BD row has path angle on in this version
    self.assertIsNone(self.params.get(support.NOTICE_ALERT))

  def test_the_fallback_is_named_and_told_before_the_first_frame(self):
    support.record_start(_real_ci(harness.UNKNOWN), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    value, text = support.support_row(stored)
    self.assertEqual(value, "Fallback")
    self.assertIn(strategy.UNKNOWN_STRATEGY, text)
    self.assertIn(strategy.UNKNOWN_STRATEGY, self.params.get(support.NOTICE_ALERT)["extra"])

  def test_the_setting_reads_off(self):
    support.record_start(_real_ci(harness.F150_2021, [{"disable_BP_lat_UI": "1", "FordPrefFirmwareLateral": "1"}]), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["active"], support.support_row(stored)[0]), (False, "Off"))
    self.assertIsNone(self.params.get(support.NOTICE_ALERT))

  def test_firmware_control_off_is_bluepilots_own_lateral(self):
    """Switched off (stored "0"): BluePilot's own lateral steers a row's module too; the row is shown, and nothing is told."""
    self.params.put_bool(support.FIRMWARE_SETTING, False, block=True)
    support.record_start(_real_ci(harness.F150_2021, [harness.FIRMWARE_OFF]), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["active"], stored["controller"], stored["level"]), (True, LateralController.classic, SupportLevel.full))
    value, text = support.support_row(stored)
    self.assertEqual(value, "BluePilot lateral")
    self.assertIn("Database Tuning is off", text)
    self.assertIsNone(self.params.get(support.NOTICE_ALERT))
    self.assertFalse(self.params.get_bool(support.FIRMWARE_ACTIVE_PARAM))
    self.assertFalse(support.tuning_grayed(self.params))

  def test_the_tuning_is_grayed_only_while_firmware_control_steers(self):
    support.record_start(_real_ci(harness.F150_2021), self.params)
    self.assertTrue(self.params.get_bool(support.FIRMWARE_ACTIVE_PARAM))
    self.assertTrue(support.tuning_grayed(self.params))
    self.params.put_bool(support.FIRMWARE_SETTING, False, block=True)  # switched off since: the next start is BluePilot's own lateral
    self.assertFalse(support.tuning_grayed(self.params))
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)
    support.record_start(_real_ci(harness.UNKNOWN), self.params)  # no row: BluePilot's own lateral, by its tuning
    self.assertFalse(self.params.get_bool(support.FIRMWARE_ACTIVE_PARAM))
    self.assertFalse(support.tuning_grayed(self.params))


class TestAnyBuild(OpenpilotTestCase):
  """"Database Tuning" runs on any BluePilot build: with it on, the car code is given the setting and a row's module is
  steered by firmware control from that start. A setting already saved on applies from the next start: nothing resets it."""

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)

  def test_the_car_code_is_given_the_setting(self):
    self.assertTrue({support.FIRMWARE_SETTING: True} in initialize_params(self.params))
    self.params.put_bool(support.FIRMWARE_SETTING, False, block=True)
    self.assertTrue({support.FIRMWARE_SETTING: False} in initialize_params(self.params))

  def test_a_row_is_steered_by_firmware_control(self):
    support.record_start(_real_ci(harness.F150_2021, initialize_params(self.params)), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["active"], stored["controller"], stored["level"]), (True, LateralController.firmware, SupportLevel.full))
    self.assertEqual(support.support_row(stored)[0], "Full")
    self.assertTrue(self.params.get_bool(support.FIRMWARE_ACTIVE_PARAM))
    self.assertTrue(support.tuning_grayed(self.params))


class TestStartRecord(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)

  def _start(self, **kwargs) -> str:
    """One car start; the notice it showed ("" for none). The onroad transition clears the last one."""
    self.params.remove(support.NOTICE_ALERT)
    support.record_start(_ci(**kwargs), self.params)
    return (self.params.get(support.NOTICE_ALERT) or {}).get("extra", "")

  def test_a_supported_car_is_told_nothing(self):
    self.assertEqual(self._start(parts=F150), "")
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["level"], stored["strategy"], stored["dataFile"]), (SupportLevel.full, *F150))

  def test_the_fallback_is_told_on_its_first_starts(self):
    """The alert is cleared by the next start whether or not anyone saw it, so one notice is shown on
    a few starts, then no more."""
    notice = self._start(parts=UNKNOWN)
    self.assertIn(strategy.UNKNOWN_STRATEGY, notice)
    self.assertIn(UNKNOWN[0], notice)
    self.assertIn("upload a route", notice)
    for _ in range(support.FALLBACK_NOTICE_STARTS - 1):
      self.assertEqual(self._start(parts=UNKNOWN), notice)
    self.assertEqual(self._start(parts=UNKNOWN), "")

  def test_no_answer_asks_for_no_route(self):
    notice = self._start()
    self.assertIn(strategy.NO_ANSWER, notice)
    self.assertNotIn("upload", notice)

  def test_a_replaced_level_points_to_the_dealer(self):
    """The 2024 F-150's first level on a truck Ford's service message covers: the notice and the
    settings row say so, and nobody is asked for a route."""
    notice = self._start(parts=("RL34-14D003-AD", "RL34-14D007-ECC", "RL34-14D004-EE"))
    self.assertIn("SSM 53105", notice)
    self.assertIn("Ask a Ford dealer to update the power steering module", notice)
    self.assertNotIn("upload", notice)
    value, text = support.support_row(self.params.get(support.SUPPORT_PARAM))
    self.assertEqual(value, "Fallback")
    self.assertIn("Ask a Ford dealer to update the power steering module.", text)
    notice = self._start(parts=("RL34-14D003-AD", "RL34-14D007-BCD", "RL34-14D004-BE"), vin="TESTVIN0000000002")
    self.assertIn(strategy.OLDER_SOFTWARE, notice)
    self.assertNotIn("SSM", notice)

  def test_changed_software_is_told_with_old_and_new(self):
    self._start(parts=F150)
    notice = self._start(parts=UNKNOWN)
    self.assertIn("changed since the last drive", notice)
    for part in (*F150, *UNKNOWN):
      self.assertIn(part, notice)
    self.assertEqual(self.params.get(support.SUPPORT_PARAM)["changedFrom"], {"strategy": F150[0], "dataFile": F150[1], "calibration": ""})
    self.assertNotIn("changed", self._start(parts=UNKNOWN))  # the start after: the change isn't told again

  def test_a_start_without_an_answer_is_not_a_change(self):
    self._start(parts=F150)
    self._start()  # the module didn't answer: on the fallback for this drive, part numbers kept
    self.assertEqual(self.params.get(support.SUPPORT_PARAM)["strategy"], F150[0])
    self.assertEqual(self._start(parts=F150), "")

  def test_another_car_is_not_a_change(self):
    self._start(parts=F150)
    self.assertEqual(self._start(parts=("RL38-14D003-AA", "RL38-14D007-DD"), vin="TESTVIN0000000001"), "")

  def test_a_module_without_a_row_is_not_told_with_the_stock_path_chosen(self):
    """"Disable BP Lateral Control" on: comma's stock code steers by choice, whatever the row; nothing is told."""
    self.assertEqual(self._start(parts=UNKNOWN, active=False), "")

  def test_a_module_without_a_row_is_not_told_with_firmware_control_off(self):
    """Firmware control off: BluePilot's own lateral steers every car by choice; nothing is told about the table."""
    self.params.put_bool(support.FIRMWARE_SETTING, False, block=True)
    self.assertEqual(self._start(parts=UNKNOWN), "")

  def test_a_car_without_the_library_is_left_alone(self):
    support.record_start(SimpleNamespace(CP=structs.CarParams(), CC=SimpleNamespace()), self.params)
    self.assertIsNone(self.params.get(support.SUPPORT_PARAM))


def _dashcam_ci(module, car=CAR.FORD_F_150_MK14, params_list=None):
  """A Ford as card holds it when it calls record_start, whose camera sends 0x3D6 and 0x186 at 16 bytes (as logged on
  a 2025 F-150): on a platform that is not a 16-byte one the real Ford interface sets dashcamOnly, and card makes the
  car passive (no steering, safety noOutput) before record_start (card.py: CP.passive = not controller_available or
  CP.dashcamOnly); on a 16-byte platform (FordFlags.TRON) it is steered."""
  from opendbc.car import gen_empty_fingerprint
  fingerprint = gen_empty_fingerprint()
  fingerprint[2] = {0x3D6: 16, 0x186: 16}
  fw = harness.car_params(car, module).carFw
  CI = interfaces[car]
  CP = CI.get_params(car, fingerprint, fw, False, False, False)
  CP.carFw, CP.carVin = fw, "TESTVIN0000000005"
  CP_SP = CI.get_params_sp(CP, car, fingerprint, fw, False, False, False)
  setup_interfaces(CI, CP, CP_SP, params_list)
  ci = CI(CP, CP_SP)
  ci.CP.passive = ci.CC is None or ci.CP.dashcamOnly
  return ci


class TestADashcamCarIsNotSteered(OpenpilotTestCase):
  """A car openpilot runs as a dashcam is not steered, whatever row its module matches: the settings row says so
  and claims no steering, and no notice says openpilot's stock code steers it."""

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)

  def test_a_16_byte_camera_on_another_platform_shows_it_is_not_steered(self):
    for module in (harness.F150_2024, harness.F150_2021, harness.UNKNOWN):
      with self.subTest(module=module):
        self.params.remove(support.SUPPORT_PARAM)
        self.params.remove(support.NOTICE_ALERT)
        ci = _dashcam_ci(module)
        self.assertTrue(ci.CP.dashcamOnly and ci.CP.passive)
        support.record_start(ci, self.params)
        value, text = support.support_row(self.params.get(support.SUPPORT_PARAM))
        self.assertEqual(value, "Not steered (dashcam only)")
        self.assertNotIn("Steers by", text)
        self.assertNotIn("steers this car", text)
        self.assertIsNone(self.params.get(support.NOTICE_ALERT))


class TestASixteenByteCarShowsItsRow(OpenpilotTestCase):
  """A car matched to a 16-byte platform whose camera sends 16-byte frames is steered (brief SIXTEEN-BYTE): the settings
  row shows its module's row, not "Not steered". With Database Tuning on, so the row steers."""

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)

  def test_the_2024_26_f150_and_the_2025_26_explorer_show_their_rows(self):
    for car, module, value, steers in ((CAR.FORD_F_150_MK14_5, harness.F150_2024, "Full", "Steers by curvature and path angle."),
                                       (CAR.FORD_EXPLORER_MK6_5, ("V1MC-14D003-AA", "V1MC-14D007-GAA"), "Curvature", "Steers by curvature."),
                                       (CAR.FORD_EXPLORER_MK6_5, ("R1MC-14D003-AH", "T1MC-14D007-FAB"), "Curvature", "Steers by curvature.")):
      with self.subTest(car=car, module=module):
        self.params.remove(support.SUPPORT_PARAM)
        ci = _dashcam_ci(module, car, FIRMWARE)
        self.assertFalse(ci.CP.dashcamOnly or ci.CP.passive)
        support.record_start(ci, self.params)
        shown, text = support.support_row(self.params.get(support.SUPPORT_PARAM))
        self.assertEqual(shown, value)
        self.assertIn(steers, text)


class TestLastAnswerGivenBack(OpenpilotTestCase):
  """A steering module that misses the start-up read is steered by the part numbers it last answered on this car:
  card's init params carry the record (FordLateralSupport) to car init, which gives them back (route
  0000001a--fd09fe8fc1: F188 missed, F10A and F124 answered). With Database Tuning on, so a row steers."""

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)

  def _start(self, module):
    from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
    CI = _real_ci(module, initialize_params(self.params))
    self.params.remove(support.NOTICE_ALERT)
    support.record_start(CI, self.params)
    return CI, self.params.get(support.SUPPORT_PARAM), (self.params.get(support.NOTICE_ALERT) or {}).get("extra", "")

  def test_a_missed_read_steers_by_the_last_answer(self):
    self._start(harness.F150_2021)
    CI, stored, notice = self._start(None)  # no answer at all this start
    self.assertEqual((stored["level"], stored["strategy"], stored["fromLastAnswer"]), (SupportLevel.full, harness.F150_2021[0], True))
    self.assertTrue(stored["pathAngle"])
    self.assertNotEqual(CI.CP_SP.safetyParam, 0)  # the panda was named the row
    self.assertEqual(notice, "")
    value, text = support.support_row(stored)
    self.assertEqual(value, "Full")
    self.assertIn("didn't answer at this start", text)
    CI, stored, _ = self._start(harness.F150_2021)  # it answers again
    self.assertFalse(stored["fromLastAnswer"])

  def test_a_start_that_contradicts_the_record_takes_the_fallback_and_keeps_the_record(self):
    """The strategy answered as before with another calibration, the data file missed: not this car's last answer
    with a gap but maybe new software. The fallback, and the record keeps the identity last answered in full, so a
    later start with no answer at all gets that back, not a mix."""
    bd, edl = (n.encode() + b"\x00" for n in harness.F150_2021)
    _, stored, _ = self._start({strategy.DID_STRATEGY: bd, strategy.DID_DATA_FILE: edl,
                                strategy.DID_CALIBRATION: b"ML34-14D004-EP\x00"})
    self.assertEqual((stored["level"], stored["calibration"]), (SupportLevel.full, "ML34-14D004-EP"))
    CI, stored, _ = self._start({strategy.DID_STRATEGY: bd, strategy.DID_CALIBRATION: b"ML34-14D004-EQ\x00"})
    self.assertEqual(stored["level"], SupportLevel.fallback)
    self.assertFalse(stored["fromLastAnswer"])
    self.assertFalse(stored["pathAngle"])
    self.assertFalse(CI.CP_SP.safetyParam & FordSafetyFlagsSP.BP_FIRMWARE)
    self.assertEqual((stored["strategy"], stored["dataFile"], stored["calibration"]),
                     (harness.F150_2021[0], harness.F150_2021[1], "ML34-14D004-EP"))
    _, stored, _ = self._start(None)
    self.assertEqual((stored["level"], stored["fromLastAnswer"], stored["calibration"]),
                     (SupportLevel.full, True, "ML34-14D004-EP"))

  def test_another_car_gets_nothing_back(self):
    self._start(harness.F150_2021)
    record = self.params.get(support.SUPPORT_PARAM)
    self.params.put(support.SUPPORT_PARAM, dict(record, vin="TESTVIN0000000004"), block=True)
    CI, stored, notice = self._start(None)
    self.assertEqual((stored["level"], stored["reason"]), (SupportLevel.fallback, strategy.NO_ANSWER))
    # no row: BluePilot's own lateral and its check (bit 5), not firmware control's (bit 6)
    self.assertTrue(CI.CP_SP.safetyParam & FordSafetyFlagsSP.BP_LATERAL)
    self.assertFalse(CI.CP_SP.safetyParam & FordSafetyFlagsSP.BP_FIRMWARE)
    self.assertIn("read again at the next start", notice)


class TestSupportRow(OpenpilotTestCase):
  def test_before_the_first_start(self):
    self.assertEqual(support.support_row(None)[0], "Not read yet")

  def test_row_names_level_parts_and_match(self):
    record = support.start_record(_ci(parts=F150).CP, _ci(parts=F150).CC.bp.status())
    value, text = support.support_row(record)
    self.assertEqual(value, "Full")
    for part in (strategy.MATCHED, *F150, "FORD_F_150_MK14", "module software"):
      self.assertIn(part, text)

  def test_degraded_shows_in_value_and_text(self):
    params = Params()
    support.record_start(_ci(parts=F150), params)
    value, text = support.support_row(support.record_degraded(params, "the module reports its inputs invalid"))
    self.assertEqual(value, "Full, degraded")
    self.assertIn("the module reports its inputs invalid", text)

  def test_a_module_that_answers_denied_says_so(self):
    """A truck built without lane centering: its module answers Denied. The row says so, whatever its level."""
    from opendbc.bluepilot_lateral.layer.health import NOT_CONFIGURED_REASON
    params = Params()
    support.record_start(_ci(parts=F150), params)
    value, text = support.support_row(support.record_degraded(params, NOT_CONFIGURED_REASON))
    self.assertEqual(value, "Lane centering denied by the steering module")
    self.assertIn(NOT_CONFIGURED_REASON, text)
    self.assertNotIn("Fallback", value)

  def test_disabled_reads_off(self):
    ci = _ci(parts=F150, active=False)
    self.assertEqual(support.support_row(support.start_record(ci.CP, ci.CC.bp.status()))[0], "Off")

  @staticmethod
  def _setting_off(parts):
    """The row with "Database Tuning" off: BluePilot's own lateral steers, whatever the database holds."""
    ci = _ci(parts=parts)
    status = ci.CC.bp.status()
    status.controller = int(LateralController.classic)
    return support.support_row(support.start_record(ci.CP, status, firmware_setting=False))

  def test_setting_off_with_the_module_in_the_database_says_it_can_be_turned_on(self):
    value, text = self._setting_off(F150)
    self.assertEqual(value, "BluePilot lateral")
    label = next(s.label for s in SETTINGS if s.key == support.FIRMWARE_SETTING)  # the library's name for it
    self.assertIn(f"BluePilot's database has this steering module: {label} can be turned on in the " +
                  "lateral settings, offroad, and applies at the next start.", text)

  def test_setting_off_without_the_module_in_the_database_says_nothing_more(self):
    value, text = self._setting_off(UNKNOWN)
    self.assertEqual(value, "BluePilot lateral")
    self.assertNotIn("can be turned on", text)


class TestRestartNotice(OpenpilotTestCase):
  """The popup the settings pages show when a setting read only at car start changes (the panda is told then)."""

  def test_a_startup_setting_asks_for_a_restart_while_the_car_is_on(self):
    for key, label in (("FordPrefFirmwareLateral", "Database Tuning"), ("disable_BP_lat_UI", "Disable BP Lateral Control"),
                       ("FordPrefSteerAngleCurvature", "Use Pinion Yaw Sensor")):
      with self.subTest(key=key):
        title, text = support.restart_notice(key, started=True)
        self.assertEqual(title, "Restart the car to finish")
        self.assertIn(label, text)
        self.assertIn("next time the car starts", text)

  def test_parked_it_says_the_next_start(self):
    title, text = support.restart_notice("FordPrefFirmwareLateral", started=False)
    self.assertEqual(title, "Applies at the next start")
    self.assertIn("Database Tuning", text)

  def test_a_per_frame_setting_shows_nothing(self):
    for key in ("custom_path_offset_curv", "FordPrefLateralControl", "LC_PID_gain_UI_curv", "not_a_setting"):
      with self.subTest(key=key):
        self.assertIsNone(support.restart_notice(key, started=True))


def _database_module():
  try:
    from opendbc.bluepilot_lateral.core import database
    return database
  except ImportError:
    return None


class TestWhichDatabase(OpenpilotTestCase):
  """The database car start used (the library's match.database), in the record the settings pages show, the reason a
  downloaded one was refused in the log, and a refused file kept removed so the next start is the build's own."""
  DOWNLOADED = SimpleNamespace(source="downloaded", commit="0123456789abcdef0123456789abcdef01234567", date="2026-12-20T23:30:00-05:00", reason="")
  REFUSED = SimpleNamespace(source="built-in", commit="", date="", reason="the downloaded database can't be read: bad")

  def setup_method(self):
    self.params = Params()
    self.params.remove(support.SUPPORT_PARAM)
    self.params.remove(support.NOTICE_ALERT)
    self.params.put_bool(support.FIRMWARE_SETTING, True, block=True)
    from openpilot.bluepilot.system import database_update
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.kept = Path(folder.name) / "database.json"
    self.kept.write_text("{}")
    patch = mock.patch.object(database_update, "PATH", self.kept)
    patch.start()
    self.addCleanup(patch.stop)

  def _start(self, database=None, parts=F150) -> dict:
    CI = _ci(parts=parts)
    if database is not None:
      CI.CC.bp.match = SimpleNamespace(database=database)
    support.record_start(CI, self.params)
    return self.params.get(support.SUPPORT_PARAM)

  def test_a_downloaded_database_is_recorded(self):
    stored = self._start(self.DOWNLOADED)
    self.assertEqual(stored["database"], {"source": "downloaded", "commit": "0123456789abcdef0123456789abcdef01234567", "date": "2026-12-20T23:30:00-05:00",
                                          "reason": ""})
    self.assertEqual(support.database_row(stored)[0], "Downloaded 2026-12-20 (0123456)")
    self.assertTrue(self.kept.exists())  # used: kept

  def test_a_library_without_downloads_is_the_built_in_database(self):
    stored = self._start()
    self.assertEqual(stored["database"]["source"], "built-in")
    self.assertEqual(support.database_row(stored)[0], "Built in")

  def test_a_refused_file_is_logged_with_its_reason_and_removed(self):
    with mock.patch.object(support.cloudlog, "warning") as warning:
      stored = self._start(self.REFUSED)
    value, text = support.database_row(stored)
    self.assertEqual(value, "Built in")
    self.assertIn("The downloaded database was not used: the downloaded database can't be read: bad.", text)
    self.assertTrue(any("can't be read: bad" in str(c) for c in warning.call_args_list), warning.call_args_list)
    self.assertFalse(self.kept.exists())

  def test_a_file_that_cannot_be_removed_does_not_stop_car_start(self):
    with mock.patch.object(Path, "unlink", side_effect=PermissionError()):
      stored = self._start(self.REFUSED)
    self.assertEqual(stored["database"]["reason"], self.REFUSED.reason)  # recorded all the same

  @unittest.skipIf(_database_module() is None, "this build's lateral library has no downloaded database (bluepilot-lateral#68)")
  def test_a_kept_file_the_build_has_caught_up_with_is_not_a_fault(self):
    """After a BluePilot update the build's own database can be as new as the file kept: the build's is used, as
    designed, so it is noted, not warned, and the file is removed."""
    caught_up = SimpleNamespace(source="built-in", commit="", date="", reason=_database_module().NOT_NEWER)
    with mock.patch.object(support.cloudlog, "warning") as warning, mock.patch.object(support.cloudlog, "info") as info:
      stored = self._start(caught_up)
    warning.assert_not_called()
    self.assertTrue(any(caught_up.reason in str(c) for c in info.call_args_list), info.call_args_list)
    self.assertEqual(support.database_row(stored)[0], "Built in")
    self.assertFalse(self.kept.exists())

  def test_a_module_not_in_the_database_is_told_to_report_then_update(self):
    value, text = support.database_row(self._start(parts=UNKNOWN))
    self.assertEqual(value, "Not in the database yet: report, then update")
    self.assertIn("built into this BluePilot version", text)  # which database it ran is still said
    self.assertIn("not in the database yet", text)
    self.assertIn("Report Firmware Status", text)
    self.assertIn("Update Database", text)
    self.assertNotIn("not in the database yet", support.database_row(self._start(parts=F150))[1])

  def test_before_the_first_start(self):
    self.assertEqual(support.database_row(None)[0], "Not read yet")

  @unittest.skipIf(_database_module() is None, "this build's lateral library has no downloaded database (bluepilot-lateral#68)")
  def test_car_init_uses_the_database_kept(self):
    """A downloaded database without the F-150's row, newer than the build: the next start reads it, so the F-150 is
    on the fallback, and the record says which database was used."""
    database = _database_module()
    built_in = database.BUILT_IN_DATABASE
    f150 = strategy.match_car(_ci(parts=F150).CP).row
    assert f150 is not None
    rows = tuple(r for r in built_in.rows if r.vehicle != f150.vehicle)
    with tempfile.TemporaryDirectory() as out:
      database.export(out, "0123456789abcdef0123456789abcdef01234567", "2026-12-20T23:30:00-05:00", [built_in.hash], rows)
      kept = str(Path(out) / database.file_name())
      support.record_start(_real_ci(harness.F150_2021, FIRMWARE + [{"FordDatabasePath": kept}]), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["level"], stored["database"]["source"]), (SupportLevel.fallback, "downloaded"))
    support.record_start(_real_ci(harness.F150_2021), self.params)  # none kept: the build's own again
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["level"], stored["database"]["source"]), (SupportLevel.full, "built-in"))

  @unittest.skipIf(_database_module() is None, "this build's lateral library has no downloaded database (bluepilot-lateral#68)")
  def test_car_init_uses_a_row_only_the_database_kept_has(self):
    """A downloaded database that adds a row for software the build has none for: that module matches at the next
    start, at the row's level."""
    database = _database_module()
    built_in = database.BUILT_IN_DATABASE
    self.assertEqual(strategy.match_car(_real_ci(harness.UNKNOWN).CP).level, SupportLevel.fallback)  # the build: no row
    f150 = next(r for r in built_in.rows if harness.F150_2021 in r.pairs)
    added = replace(f150, vehicle="A module added by download", pairs=(harness.UNKNOWN,))
    with tempfile.TemporaryDirectory() as out:
      database.export(out, "0123456789abcdef0123456789abcdef01234567", "2026-12-20T23:30:00-05:00", [built_in.hash],
                      (*built_in.rows, added))
      kept = str(Path(out) / database.file_name())
      support.record_start(_real_ci(harness.UNKNOWN, FIRMWARE + [{"FordDatabasePath": kept}]), self.params)
    stored = self.params.get(support.SUPPORT_PARAM)
    self.assertEqual((stored["level"], stored["controller"], stored["database"]["source"]),
                     (SupportLevel[f150.level], LateralController.firmware, database.DOWNLOADED))
    _real_ci(harness.F150_2021)  # leave the build's own for the tests after this one
