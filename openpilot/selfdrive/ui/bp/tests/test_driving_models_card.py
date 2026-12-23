"""
The comma 3X home always shows the Driving Models card: the on-device model alone (with the empty big-model slot)
until a chestnut or JetLink is detected, then the big model beside it (driving_models.view, tested in
bluepilot/jetlink_adapter/tests/test_driving_models.py). Only the home's own condition hides it. The comma four's
page is there only while a big model is in play (test_driving_models_page_mici.py).
"""
import unittest
from unittest import mock

from openpilot.selfdrive.ui.bp.lib import driving_models


class TestCardWidgets(unittest.TestCase):
  def test_tici_card_always_visible_but_for_the_home_s_own_condition(self):
    from bluepilot.ui.widgets import model_info
    with mock.patch.object(model_info, 'ViewReader'):
      widget = model_info.ModelInfoWidget()
    self.assertTrue(widget.is_visible)
    widget.set_visible(False)
    self.assertFalse(widget.is_visible)

  def test_on_device_model_alone_without_a_big_model(self):
    v = driving_models.view("Small One")
    self.assertIsNone(v.big)
    self.assertEqual((v.small.name, v.small.tag), ("Small One", ""))
    self.assertIsNotNone(driving_models.view("Small One", chestnut_state='ready').big)


if __name__ == '__main__':
  unittest.main()
