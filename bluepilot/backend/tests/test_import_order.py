"""The Companion's backend imports cleanly in a fresh interpreter, whichever module comes first (#321)."""
import subprocess
import sys
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

BACKEND = Path(BASEDIR) / "bluepilot" / "backend"


class TestEachModuleImportsFirst(unittest.TestCase):
  def test_companion_route_dates(self):
    result = subprocess.run([sys.executable, "-c", """from bluepilot.backend import companion
assert companion.parse_route_datetime('2026-01-01--10-20-30').isoformat() == '2026-01-01T10:20:30'
"""], cwd=BASEDIR, capture_output=True, text=True, timeout=60)
    self.assertEqual(result.returncode, 0, result.stderr)

  def test_each_backend_module_imports_in_a_fresh_interpreter(self):
    modules = sorted(p.stem for p in BACKEND.glob("*.py") if p.stem != "__init__")
    modules += sorted(p.name for p in BACKEND.iterdir() if (p / "__init__.py").is_file() and p.name != "tests")
    self.assertGreater(len(modules), 5)  # the modules were found
    for module in modules:
      with self.subTest(module=module):
        result = subprocess.run([sys.executable, "-c", f"import bluepilot.backend.{module}"],
                                cwd=BASEDIR, capture_output=True, text=True, timeout=60)
        last_line = (result.stderr.strip().splitlines() or [""])[-1]
        self.assertEqual(result.returncode, 0, f"bluepilot.backend.{module}: {last_line}")


if __name__ == "__main__":
  unittest.main()
