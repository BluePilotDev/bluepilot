"""A settings row hidden while it measures itself must come back at its real height (#586).

A row stores its height and re-measures only when its description opens or closes. Leaving the settings screen closes
every description (show_event); a row hidden at that moment used to measure itself as 0 and kept 0 when shown again,
so the comma 3X scroller drew the next row over it.

No window here: fonts and textures are stubbed.
"""
from unittest import mock

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.ui.lib.application import gui_app


class TestHiddenRowHeight(OpenpilotTestCase):
  def setUp(self):
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture())):
      patch.start()
      self.addCleanup(patch.stop)

  def _rows(self):
    from openpilot.system.ui.widgets.list_view import ListItem
    from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP
    return {
      "ListItem": ListItem(title="Row", description="A description that opens under the row.", action_item=None),
      "ListItemSP": ListItemSP(title="Row", description="A description that opens under the row."),
    }

  def test_row_hidden_while_screen_shown_keeps_its_height(self):
    for name, row in self._rows().items():
      with self.subTest(row=name):
        visible = [True]
        row.set_visible(lambda visible=visible: visible[0])
        closed = row.rect.height

        row._set_description_visible(True)  # 1. open the description (what a tap does)
        opened = row.rect.height
        visible[0] = False                   # 2. hide the row
        row.show_event()                     # 3. leave the settings screen and come back
        visible[0] = True                    # 4. show the row again

        self.assertGreater(closed, 0)
        self.assertGreater(opened, closed)
        self.assertEqual(row.rect.height, closed)
        row._set_description_visible(True)
        self.assertEqual(row.rect.height, opened)
        row._set_description_visible(False)
        self.assertEqual(row.rect.height, closed)


class TestNoResetMenuLayout(OpenpilotTestCase):
  """"Reset Menu Layout" was the workaround for this bug; with the fix it is gone from BluePilot's settings."""

  def setUp(self):
    from openpilot.selfdrive.ui.ui_state import ui_state
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", return_value=rl.Texture()),
                  mock.patch.object(ui_state, "params", Params()),
                  mock.patch.object(ui_state, "update_params")):
      patch.start()
      self.addCleanup(patch.stop)

  def test_settings_have_no_reset_menu_layout_row(self):
    from openpilot.selfdrive.ui.bp.layouts.settings.bluepilot import BluePilotLayout
    titles = [item.title for item in BluePilotLayout()._scroller._items if hasattr(item, "title")]
    self.assertTrue("Report Firmware Status" in titles, titles)
    self.assertFalse("Reset Menu Layout" in titles, titles)
