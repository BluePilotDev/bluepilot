"""Each portal package imports cleanly when it is the first one imported (#321).

storage, routes and video import from each other. One process only shows the first order it
happened to use, so each package is imported in a fresh interpreter."""
import subprocess
import sys
import unittest
from pathlib import Path

from openpilot.common.basedir import BASEDIR

BACKEND = Path(BASEDIR) / "bluepilot" / "backend"


class TestEachPackageImportsFirst(unittest.TestCase):
  def test_each_backend_package_imports_in_a_fresh_interpreter(self):
    packages = sorted(p.name for p in BACKEND.iterdir() if (p / "__init__.py").is_file() and p.name != "tests")
    self.assertGreater(len(packages), 5)  # the packages were found
    for pkg in packages:
      with self.subTest(package=pkg):
        result = subprocess.run([sys.executable, "-c", f"import bluepilot.backend.{pkg}"],
                                cwd=BASEDIR, capture_output=True, text=True, timeout=60)
        last_line = (result.stderr.strip().splitlines() or [""])[-1]
        self.assertEqual(result.returncode, 0, f"bluepilot.backend.{pkg}: {last_line}")


if __name__ == "__main__":
  unittest.main()
