"""What the comma's own sources say about each param, for the settings sunnylink's schema doesn't describe.

- Flags and types: ``params_keys.h``, read as text. ``Params.all_keys(flag)`` can't be used: its C binding returns
  every key through one shared buffer, so the names come back overwritten.
- Labels: the on-device settings panels, parsed (never imported). A control bound with ``param="Key"`` gives that
  key its title and description, and ``PanelInfo("Label", Layout())`` names the panel a file defines.
- Use: string literals across the Python sources. A key only migration code reads is a retired setting; a key read
  by control, monitoring, model or car code changes how the car drives.

Everything is read once per process: the sources don't change while it runs.
"""
from __future__ import annotations

import ast
import os
import re
from dataclasses import dataclass, field
from functools import cache, wraps
from pathlib import Path
import threading

ROOT = Path(__file__).resolve().parents[2]
OPENPILOT = ROOT / "openpilot"
UI = OPENPILOT / "selfdrive" / "ui"
SOURCE_ROOTS = (OPENPILOT, ROOT / "bluepilot", ROOT / "opendbc_repo" / "opendbc" / "car")
SKIP_DIRS = {"tests", "test", "node_modules", "third_party", "tinygrad_repo", "teleoprtc_repo", "msgq_repo", "rednose_repo",
             "mobile", "web", "dist", "build", "__pycache__", "debug"}
# Code that only moves, mirrors, describes or edits params, so a key it names isn't in use for that alone.
PARAM_PLUMBING = ("params_migration", "/sunnylink/", "/layouts/settings/", "/bluepilot/backend/", "/bluepilot/system/bluetooth/",
                  "/bluepilot/system/sunnylink_settings", "/system/manager/manager.py", "/tools/")
# Code that controls the car: a setting it reads affects driving.
DRIVING_CODE = ("/selfdrive/controls/", "/selfdrive/monitoring/", "/selfdrive/locationd/", "/openpilot/selfdrive/car/",
                "/sunnypilot/selfdrive/car/", "/selfdrive/modeld/", "/sunnypilot/modeld", "/livedelay/", "/mads/",
                "/opendbc/car/", "/selfdrive/pandad/")
# A param whose name says it holds a credential or a key is never shown, whatever its flags.
SECRET = re.compile(r"(Key|Keys|Token|Password|Secret|Cert|Certificate)$")
ENTRY = re.compile(r'\{"(\w+)",\s*\{([^,}]+),\s*(\w+)')
LITERAL = re.compile(r"""["']([A-Za-z][A-Za-z0-9_]{1,79})["']""")
WRITES = {"put", "put_bool", "put_nonblocking", "put_bool_nonblocking", "remove", "_toggle_callback"}


@dataclass(frozen=True)
class ParamFlags:
  flags: frozenset[str]
  type: str

  @property
  def backup(self):
    return "BACKUP" in self.flags

  @property
  def development_only(self):
    return "DEVELOPMENT_ONLY" in self.flags


@cache
def param_flags() -> dict[str, ParamFlags]:
  text = (OPENPILOT / "common" / "params_keys.h").read_text()
  return {key: ParamFlags(frozenset(flag.strip() for flag in flags.split("|")), kind) for key, flags, kind in ENTRY.findall(text)}


def _sources():
  for root in SOURCE_ROOTS:
    for directory, dirs, files in os.walk(root):
      dirs[:] = [name for name in dirs if name not in SKIP_DIRS and not name.startswith(".")]
      for name in files:
        if name.endswith(".py") and not name.startswith("test_"):
          yield Path(directory, name)


_PARSE_LOCK = threading.RLock()


def _once(function):
  """functools.cache, computed by one caller at a time. The Bluetooth service builds the catalog on a thread as it starts
  (companion_gatt.warm_settings), and a phone's request that arrives meanwhile waits for that result rather than parsing
  the same sources again beside it."""
  cached = cache(function)

  @wraps(function)
  def once():
    with _PARSE_LOCK:
      return cached()
  return once


@dataclass
class Uses:
  live: set[str] = field(default_factory=set)
  driving: set[str] = field(default_factory=set)


@_once
def uses() -> Uses:
  """Which param keys the code reads (outside param plumbing), and which driving code reads."""
  keys = set(param_flags())
  result = Uses()
  for path in _sources():
    try:
      found = keys.intersection(LITERAL.findall(path.read_text(errors="ignore")))
    except OSError:
      continue
    if not found:
      continue
    text = "/" + path.relative_to(ROOT).as_posix()
    if not any(part in text for part in PARAM_PLUMBING):
      result.live |= found
    if any(part in text for part in DRIVING_CODE):
      result.driving |= found
  return result


@dataclass(frozen=True)
class PanelControl:
  title: str | None
  description: str | None
  panel: str | None
  bound: bool  # a control bound with param=, rather than a value a handler writes


def _literal(node):
  """The text of 'x', tr('x'), tr_noop('x') or lambda: tr('x')."""
  if isinstance(node, ast.Constant) and isinstance(node.value, str):
    return node.value.strip() or None
  if isinstance(node, ast.Lambda):
    return _literal(node.body)
  if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in ("tr", "tr_noop") and node.args:
    return _literal(node.args[0])
  return None


def _call_name(node: ast.Call):
  return node.func.attr if isinstance(node.func, ast.Attribute) else getattr(node.func, "id", "")


@_once
def panel_controls() -> dict[str, PanelControl]:
  """Each param the comma's settings panels show or set, with the title and description a bound control gives it
  and the name of the panel that shows it."""
  keys = param_flags()
  files = [path for path in UI.rglob("*.py") if "settings" in path.relative_to(UI).parts and "tests" not in path.parts]
  trees = {}
  for path in files:
    try:
      trees[path] = ast.parse(path.read_text())
    except (OSError, SyntaxError):
      continue
  labels: dict[str, str] = {}
  for tree in trees.values():
    for node in ast.walk(tree):
      if isinstance(node, ast.Call) and _call_name(node) == "PanelInfo" and len(node.args) >= 2:
        label, layout = _literal(node.args[0]), node.args[1]
        if label and isinstance(layout, ast.Call) and (name := _call_name(layout)):
          labels.setdefault(name, label)
  controls: dict[str, PanelControl] = {}
  for _, tree in sorted(trees.items()):
    panel = next((labels[node.name] for node in ast.walk(tree) if isinstance(node, ast.ClassDef) and node.name in labels), None)
    for node in ast.walk(tree):
      if not isinstance(node, ast.Call):
        continue
      bound = [key for kw in node.keywords if kw.arg == "param" and (key := _literal(kw.value)) in keys]
      for key in bound:
        title = _literal(node.args[0]) if node.args else next((_literal(kw.value) for kw in node.keywords if kw.arg == "title"), None)
        description = _literal(node.args[1]) if len(node.args) > 1 else \
          next((_literal(kw.value) for kw in node.keywords if kw.arg == "description"), None)
        previous = controls.get(key)
        if previous is None or not previous.bound or (previous.title is None and title):
          controls[key] = PanelControl(title, description, panel or (previous.panel if previous else None), True)
      if not bound and _call_name(node) in WRITES:
        key = next((key for arg in node.args if (key := _literal(arg)) in keys), None)
        if key and key not in controls:
          controls[key] = PanelControl(None, None, panel, False)
  return controls


def humanize(key: str) -> str:
  """'BPConnectBackend' -> 'BP Connect Backend', 'pc_blend_ratio_high' -> 'Pc blend ratio high'."""
  words = re.sub(r"(?<=[a-z0-9])(?=[A-Z])|(?<=[A-Z])(?=[A-Z][a-z])", " ", key).replace("_", " ").split()
  text = " ".join(words)
  return text[:1].upper() + text[1:]


def prefix(key: str) -> str:
  """The first word of a key, as a group name: 'GsmApn' -> 'Gsm', 'BPUseKonik' -> 'BP', 'lane_change' -> 'Lane'."""
  word = re.match(r"[A-Z]+(?=[A-Z][a-z])|[A-Z]?[a-z0-9]+|[A-Z]+", key)
  text = word.group(0) if word else key
  return text[:1].upper() + text[1:]
