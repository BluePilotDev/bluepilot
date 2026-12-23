"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import dataclasses
import unittest

from openpilot.cereal import custom
from opendbc.bluepilot_lateral.host_types import LateralInputs


class TestLateralInputsSchema(unittest.TestCase):
  """BluePilot: the Ford car code reads CarControlSP.lateralInputs straight from the capnp message, so it carries
  every field of the library's LateralInputs, and a field controlsd_ext leaves unfilled reads the library's default
  (pandaLateralAllowed and pandaCarSafety true: a false one would hold BluePilot's lateral off)."""

  def test_every_library_field_reads_its_default(self):
    unfilled = custom.CarControlSP.new_message().as_reader().lateralInputs
    for f in dataclasses.fields(LateralInputs):
      with self.subTest(field=f.name):
        if f.default is dataclasses.MISSING:  # the model arrays: empty lists
          self.assertEqual(list(getattr(unfilled, f.name)), [])
        else:
          self.assertEqual(getattr(unfilled, f.name), f.default)


if __name__ == "__main__":
  unittest.main()
