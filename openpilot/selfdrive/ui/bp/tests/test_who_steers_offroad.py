"""Database Tuning and Disable BP Lateral Control, the two settings that choose who steers, on the comma 3X and comma
four lateral settings, on any BluePilot build: listed, changed only offroad (both are read at car start), and named and
described with the lateral library's own text (params/manifest.py). Use Pinion Yaw Sensor, read at car start too, the
same way: on the comma 3X BluePilot page and the comma four vehicle settings.

No window here: fonts and textures are stubbed, and a tap is fed through the widget's own event handling with drawing
patched out (test_lanefull_toggles.py).
"""
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.tests.test_lanefull_toggles import _tap
from openpilot.system.ui.lib.application import gui_app
from opendbc.bluepilot_lateral.params.manifest import SETTINGS

CHOOSERS = ("FordPrefFirmwareLateral", "disable_BP_lat_UI")
PINION = "FordPrefSteerAngleCurvature"
MANIFEST = {s.key: s.description for s in SETTINGS}
LABELS = {s.key: s.label for s in SETTINGS}


class _Case(OpenpilotTestCase):
  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    self.ui_state = ui_state
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "started", False),
                  mock.patch("raylib_nb.get_time", return_value=0.0)):
      patch.start()
      self.addCleanup(patch.stop)
    for key in (*CHOOSERS, PINION):
      Params().put_bool(key, False, block=True)


class TestTiciWhoSteers(_Case):
  ATTRS = {"FordPrefFirmwareLateral": "_firmware_lateral", "disable_BP_lat_UI": "_disable_BP_lat"}
  HEADER = "_lateral_header"

  def _layout(self, started: bool):
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    self.ui_state.started = started
    layout = BluePilotLayout()
    layout.show_event()
    return layout

  def _items(self, started: bool):
    layout = self._layout(started)
    return {key: getattr(layout, attr) for key, attr in self.ATTRS.items()}

  def test_listed_and_named_with_the_manifest_label(self):
    layout = self._layout(started=False)
    for key, attr in self.ATTRS.items():
      with self.subTest(key=key):
        item = getattr(layout, attr)
        header = getattr(layout, self.HEADER)  # Database Tuning sits in its own sub-section of it (#807)
        self.assertTrue(item in header._managed_items + [i for nested in header._nested_headers for i in nested._managed_items])
        self.assertEqual(item.title, LABELS[key])

  def _tap(self, item):
    with mock.patch.object(item.action_item.toggle, "_render"):
      return _tap(item.action_item)

  def test_changed_offroad(self):
    for key, item in self._items(started=False).items():
      with self.subTest(key=key):
        self.assertTrue(item.action_item.enabled)
        with mock.patch("openpilot.selfdrive.ui.bp.layouts.settings.bluepilot.gui_app.push_widget"):
          self.assertEqual(self._tap(item), [(key, True)])

  def test_not_changed_onroad(self):
    for key, item in self._items(started=True).items():
      with self.subTest(key=key):
        self.assertFalse(item.action_item.enabled)
        self.assertEqual(self._tap(item), [])
        self.assertFalse(Params().get_bool(key))
        self.assertTrue("Change it offroad" in item.description)

  def test_described_with_the_manifest_text(self):
    for started in (False, True):
      for key, item in self._items(started).items():
        with self.subTest(key=key, started=started):
          self.assertTrue(item.description.endswith(MANIFEST[key]), item.description)


class TestMiciWhoSteers(_Case):
  ATTRS = {"FordPrefFirmwareLateral": "firmware_lateral", "disable_BP_lat_UI": "disable_BP_lat"}
  MODULE = "openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici"

  def _layout(self, started: bool):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici import LateralLayoutMici
    self.ui_state.started = started
    layout = LateralLayoutMici()
    layout.show_event()
    return layout

  def _items(self, started: bool):
    layout = self._layout(started)
    return {key: getattr(layout, attr) for key, attr in self.ATTRS.items()}

  def test_listed_and_named_with_the_manifest_label(self):
    layout = self._layout(started=False)
    for key, attr in self.ATTRS.items():
      with self.subTest(key=key):
        item = getattr(layout, attr)
        self.assertTrue(item in layout._scroller.items)
        self.assertEqual(item.text, LABELS[key])

  def _tap(self, item):
    with mock.patch.object(item, "_render"):
      return _tap(item)

  def test_changed_offroad(self):
    for key, item in self._items(started=False).items():
      with self.subTest(key=key):
        self.assertTrue(item.enabled)
        self.assertEqual(item.value, "")
        with mock.patch(f"{self.MODULE}.gui_app.push_widget"):
          self.assertEqual(self._tap(item), [(key, True)])

  def test_not_changed_onroad(self):
    for key, item in self._items(started=True).items():
      with self.subTest(key=key):
        self.assertFalse(item.enabled)
        self.assertEqual(item.value, "Offroad only")
        self.assertEqual(self._tap(item), [])
        self.assertFalse(Params().get_bool(key))

  def test_enabled_again_when_the_car_turns_off(self):
    items = self._items(started=True)
    self.ui_state.started = False
    for key, item in items.items():
      with self.subTest(key=key):
        self.assertTrue(item.enabled)


class TestTiciPinionYawSensor(TestTiciWhoSteers):
  ATTRS = {PINION: "_steer_angle_curvature"}
  HEADER = "_vehicle_header"


class TestMiciPinionYawSensor(TestMiciWhoSteers):
  ATTRS = {PINION: "steer_angle_curvature"}
  MODULE = "openpilot.selfdrive.ui.bp.mici.layouts.settings.lateral_mici"  # show_restart_notice lives there

  def _layout(self, started: bool):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.vehicle_mici import VehicleLayoutMici
    self.ui_state.started = started
    layout = VehicleLayoutMici()
    layout.show_event()
    return layout
