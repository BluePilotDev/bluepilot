"""
BluePilot: the JetLink lines in the device's swaglog, for the Big Model panel's log view (layouts/settings/big_model_log.py).

JetLink's provisioning run is a worker process. Its cloudlog lines, the traceback of a failed run among them, go to the
swaglog files in Paths.swaglog_root(), not to the owner's own log. This reads the newest swaglog files and keeps the
records that name JetLink. Each swaglog line is a JSON record; a line that is not one, or not JetLink's, is skipped.

Pure apart from the files it reads, so it runs on a thread and the tests point it at a folder.
"""
import json
import os
from collections import deque
from datetime import datetime

from openpilot.common.hardware.hw import Paths

SWAGLOG_PREFIX = 'swaglog.'
TYPE_SUFFIX_SEPARATOR = '$'
# the newest swaglog files read, and the newest JetLink lines kept
FILES = 4
LINES = 400
MISSING = "The log folder is missing."
EMPTY = "No JetLink lines in the logs."


def field(data: dict, name: str):
  """A swaglog field. swaglog suffixes some keys with their type ("msg$s"), so the suffixed key counts too."""
  if name in data:
    return data[name]
  for key, value in data.items():
    if key.split(TYPE_SUFFIX_SEPARATOR, 1)[0] == name:
      return value
  return None


def format_record(raw: str) -> str | None:
  """One swaglog line as text, or None when it is not JetLink's."""
  if 'jetlink' not in raw.lower():
    return None
  try:
    data = json.loads(raw)
  except ValueError:
    return None
  if not isinstance(data, dict):
    return None
  msg = field(data, 'msg')
  msg = "" if msg is None else msg if isinstance(msg, str) else json.dumps(msg, default=str)
  module = str(field(data, 'module') or field(data, 'name') or '')
  if 'jetlink' not in f"{module} {msg}".lower():
    return None
  level = str(field(data, 'levelname') or field(data, 'level') or 'INFO').upper()
  created = field(data, 'created')
  stamp = datetime.fromtimestamp(created).strftime('%H:%M:%S') if isinstance(created, (int, float)) else "--:--:--"
  text = f"{stamp} {level} {msg}"
  exc = field(data, 'exc_info') or field(data, 'exc_text')
  if isinstance(exc, str) and exc:
    text += "\n" + exc.rstrip()
  return text


def read_lines(log_dir: str | None = None, files: int = FILES, keep: int = LINES) -> tuple[list[str], str]:
  """The newest JetLink lines, oldest first, and the reason there are none ("" when there are lines)."""
  root = log_dir or Paths.swaglog_root()
  try:
    names = sorted(name for name in os.listdir(root) if name.startswith(SWAGLOG_PREFIX))
  except OSError:
    return [], MISSING
  lines: deque[str] = deque(maxlen=keep)
  for name in names[-files:]:
    try:
      with open(os.path.join(root, name), encoding='utf-8', errors='replace') as fh:
        for raw in fh:
          if text := format_record(raw.strip()):
            lines.append(text)
    except OSError:
      continue
  return list(lines), "" if lines else EMPTY
