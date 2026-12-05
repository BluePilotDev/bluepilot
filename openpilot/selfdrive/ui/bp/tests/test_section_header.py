"""BluePilot's 3X settings sections (selfdrive/ui/bp/widgets/section_header.py): the count on a section's card."""
import unittest
from unittest import mock

import raylib_nb as rl

from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget


class Item(Widget):
  def _render(self, rect):
    pass


class TestSectionCount(unittest.TestCase):
  def setUp(self):
    patcher = mock.patch.object(gui_app, "font", return_value=rl.Font())
    patcher.start()
    self.addCleanup(patcher.stop)

  def header(self, items):
    from openpilot.selfdrive.ui.bp.widgets.section_header import CollapsibleSectionHeader
    header = CollapsibleSectionHeader("Section")
    header.set_items(items)
    return header

  def test_counts_its_items(self):
    self.assertEqual(self.header([Item(), Item()]).item_count(), 2)

  def test_a_hidden_item_is_not_counted(self):
    hidden = Item()
    header = self.header([Item(), hidden])
    header.set_item_visible(hidden, False)
    self.assertEqual(header.item_count(), 1)

  def test_a_nested_section_counts_what_is_inside_it(self):
    # the Lateral card: its own items, then two sub-sections
    angle = self.header([Item(), Item(), Item()])
    curvature = self.header([Item(), Item()])
    lateral = self.header([Item(), angle, curvature])
    lateral.set_nested_headers([angle, curvature])
    self.assertEqual(lateral.item_count(), 1 + 3 + 2)


if __name__ == "__main__":
  unittest.main()
