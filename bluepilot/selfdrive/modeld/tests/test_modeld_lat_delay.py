"""Exercise the stock model loop's delay setup without starting cameras or the model."""
import ast
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from openpilot.sunnypilot.livedelay.helpers import get_lat_delay

MODELD = Path(__file__).resolve().parents[4] / "openpilot" / "selfdrive" / "modeld" / "modeld.py"


def assign_delay(node: ast.AST, target: str) -> bool:
  return isinstance(node, ast.Assign) and any(ast.unparse(t) == target for t in node.targets)


class TestModeldLatDelay(unittest.TestCase):
  def test_action_delay_uses_the_selected_delay_in_bluepilot(self):
    main = next(n for n in ast.parse(MODELD.read_text()).body if isinstance(n, ast.FunctionDef) and n.name == "main")
    loop = next(n for n in ast.walk(main) if isinstance(n, ast.While) and any(assign_delay(s, "model.lat_delay") for s in n.body))
    setup = [s for s in loop.body if assign_delay(s, "model.lat_delay") or assign_delay(s, "lat_delay")
             or (isinstance(s, ast.If) and any(assign_delay(b, "lat_delay") for b in s.body))]
    delay_setup = compile(ast.Module(body=setup, type_ignores=[]), str(MODELD), "exec")
    for bluepilot, live_learning, expected in ((True, False, 0.24), (True, True, 0.36), (False, False, 0.36)):
      with self.subTest(bluepilot=bluepilot, live_learning=live_learning):
        params = Mock()
        params.get_bool.return_value = live_learning
        params.get.return_value = "0.21"
        namespace = {
          "get_lat_delay": get_lat_delay,
          "is_bluepilot": Mock(return_value=bluepilot),
          "params": params,
          "model": SimpleNamespace(),
          "sm": {"lateralDelay": SimpleNamespace(lateralDelay=0.33)},
          "LAT_SMOOTH_SECONDS": 0.03,
        }
        exec(delay_setup, namespace)
        self.assertAlmostEqual(namespace["lat_delay"], expected)
