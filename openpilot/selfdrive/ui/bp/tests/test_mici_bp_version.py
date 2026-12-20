"""The comma four shows BluePilot's version (BPVERSION), not sunnypilot's (the Version param and updated's descriptions):
on the home's version line, the Software panel's version card and install now, and the update alert."""
import os
import tempfile
from typing import Any
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.lib import home_cards as hc
from openpilot.selfdrive.ui.bp.lib import update_notes

NEW = "0.10.2 / bp-8.0-tony-dev / d41e2a9 / Dec 06"  # updated's description: sunnypilot's version first


class TestHomeVersionLine(OpenpilotTestCase):
  def test_bluepilots_version_in_place_of_sunnypilots(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import home
    view: Any = home.BpMiciHomeLayout.__new__(home.BpMiciHomeLayout)
    upstream = ("0.10.1", "bp-8.0-tony-dev", "abc1234", "Nov 29")
    with mock.patch.object(home.MiciHomeLayoutSP, "_get_version_text", return_value=upstream):
      with mock.patch.object(home.hc, "bp_version", return_value="8.0.0"):
        self.assertEqual(view._get_version_text(), ("8.0.0", "bp-8.0-tony-dev", "abc1234", "Nov 29"))
      with mock.patch.object(home.hc, "bp_version", return_value=""):  # BPVERSION unreadable: upstream's
        self.assertEqual(view._get_version_text(), upstream)
    with mock.patch.object(home.MiciHomeLayoutSP, "_get_version_text", return_value=None):
      self.assertIsNone(view._get_version_text())

  def test_bpversion_is_read(self):
    self.assertTrue(hc.bp_version())


class TestNewBuildVersion(OpenpilotTestCase):
  def setUp(self):
    update_notes._new_bp_versions.clear()
    self.root = tempfile.mkdtemp()

  def write(self, version: str) -> None:
    with open(os.path.join(self.root, "BPVERSION"), "w") as f:
      f.write(version + "\n")

  def test_read_from_the_finalized_copy_once_per_description(self):
    self.assertEqual(update_notes.new_bp_version(NEW, self.root), "")  # not there yet: not remembered
    self.write("8.0.1")
    self.assertEqual(update_notes.new_bp_version(NEW, self.root), "8.0.1")
    self.write("8.0.2")
    self.assertEqual(update_notes.new_bp_version(NEW, self.root), "8.0.1")  # same update: no second read
    self.assertEqual(update_notes.new_bp_version("other", self.root), "8.0.2")


class TestUpdateAlert(OpenpilotTestCase):
  def test_names_bluepilots_version(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import offroad_alerts_bp as oa
    self.assertEqual(oa.update_text(NEW, "8.0.1"), "Update available. BluePilot 8.0.1 (Dec 06) is ready to install. Tap to update.")
    self.assertNotIn("0.10.2", oa.update_text(NEW, ""))
    self.assertNotIn("sunnypilot", oa.update_text(NEW, "8.0.1"))

  def test_refresh_replaces_upstreams_text_when_shown(self):
    from openpilot.selfdrive.ui.bp.mici.layouts import offroad_alerts_bp as oa
    alerts: Any = oa.MiciOffroadAlertsBP.__new__(oa.MiciOffroadAlertsBP)
    alert = mock.Mock(key=oa.UPDATE_ALERT, visible=True, text="Update available. sunnypilot 0.10.2 (Dec 06) is ready")
    alerts.sorted_alerts = [alert]
    with (mock.patch.object(oa.MiciOffroadAlerts, "_refresh", return_value=1),
          mock.patch.object(oa.update_notes, "new_bp_version", return_value="8.0.1")):
      self.assertEqual(alerts._refresh({"UpdaterNewDescription": NEW}), 1)
      self.assertEqual(alert.text, oa.update_text(NEW, "8.0.1"))
      alert.visible, alert.text = False, ""
      alerts._refresh({"UpdaterNewDescription": NEW})
      self.assertEqual(alert.text, "")


class TestSoftwarePanel(OpenpilotTestCase):
  def test_install_now_names_the_new_builds_bluepilot_version(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici as um
    button: Any = um.InstallUpdateButtonBP.__new__(um.InstallUpdateButtonBP)
    button.get_value, button.set_value = mock.Mock(return_value="0.10.2 (bp-8.0-tony-dev)"), mock.Mock()
    params = mock.Mock(get=mock.Mock(return_value=NEW), get_bool=mock.Mock(return_value=True))
    with (mock.patch.object(um.InstallUpdateButton, "_update_state"), mock.patch.object(um.ui_state, "params", params),
          mock.patch.object(um.update_notes, "new_bp_version", return_value="8.0.1")):
      um.InstallUpdateButtonBP._update_state(button)
    button.set_value.assert_called_once_with("8.0.1 (bp-8.0-tony-dev)")
