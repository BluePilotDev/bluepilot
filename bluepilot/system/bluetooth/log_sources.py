"""Find the logs a comma has and read them in bounded pages for the Companion log viewer.

Every source is discovered on the device: a source whose file, directory, tmux session or tool is missing is left
out. A line is [time, level, text]: time in Unix seconds or None, level one of D I W E C or None.

The manager source reads the `comma` tmux session with list-panes and capture-pane only. It never sends keys.
"""
from datetime import UTC, datetime
import glob
import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
from threading import Timer

TEXT_LIMIT = 1536
TAIL_BYTES = 256 * 1024
TMUX_SESSION = "comma"
TMUX_HISTORY = 2000
TMUX_COMMANDS = frozenset({"list-panes", "capture-pane"})
JOURNAL_TIMEOUT = 3
MAX_UNITS = 16
MAX_FILES = 24
MAX_DAEMONS = 12
# swaglog daemons worth their own entry, with a label. Any other daemon found in the newest file is listed by name.
DAEMON_LABELS = {
  "manager": "Manager (swaglog)", "updated": "Updater", "athenad": "athena", "sunnylinkd": "sunnylink",
  "sunnylink": "sunnylink", "pandad": "pandad", "controlsd": "controlsd", "card": "card", "selfdrived": "selfdrived",
  "hardwared": "hardwared", "loggerd": "loggerd", "uploader": "Uploader", "ui": "UI",
}
UNIT_PREFIXES = ("comma", "bluepilot", "sunnylink", "athena", "updater", "openpilot")
UNIT_NAMES = {"NetworkManager.service", "ModemManager.service", "ssh.service", "weston.service", "systemd-journald.service"}
LOG_FILE_PATTERNS = ("/tmp/bp_*.log", "/tmp/bp_*.log.1", "/data/bluepilot*/*.log", "/data/bluepilot*/*/*.log")
LEVELS = {"DEBUG": "D", "INFO": "I", "WARNING": "W", "WARN": "W", "ERROR": "E", "CRITICAL": "C", "FATAL": "C"}


def _now():
  return round(datetime.now(UTC).timestamp(), 3)


def _clip(text):
  text = text.replace("\x00", "")
  return text if len(text) <= TEXT_LIMIT else text[:TEXT_LIMIT - 1] + "…"


def _swaglog_root():
  try:
    from openpilot.common.hardware.hw import Paths

    return Path(Paths.swaglog_root())
  except ImportError:
    return Path("/data/log")


def _crash_root():
  try:
    from openpilot.common.hardware.hw import Paths

    return Path(Paths.crash_log_root())
  except ImportError:
    return Path("/data/community/crashes")


def _regular_file(path):
  try:
    info = os.lstat(path)
  except OSError:
    return False
  return stat.S_ISREG(info.st_mode) and info.st_size > 0 and os.access(path, os.R_OK)


# --- Byte-range helpers shared by file readers -------------------------------------------------------------------

def read_forward(path, start, limit, count):
  """Up to count complete lines from start within limit bytes. Returns (lines, end offset, file size).

  A line longer than a whole page is handed over clipped so following never stalls on it.
  """
  with open(path, "rb") as file:
    size = os.fstat(file.fileno()).st_size
    if start > size:
      start = 0
    file.seek(start)
    chunk = file.read(min(limit, size - start))
  cut = chunk.rfind(b"\n")
  if cut < 0:
    if len(chunk) < limit:
      return [], start, size
    cut = len(chunk) - 1
  body = chunk[:cut + 1]
  parts = body.split(b"\n")
  if body.endswith(b"\n"):
    parts.pop()
  parts = parts[:count]
  consumed = min(len(body), sum(len(part) + 1 for part in parts))
  return [part.decode(errors="replace") for part in parts], start + consumed, size


def read_backward(path, end, limit, count):
  """Up to count complete lines that end at or before end. Returns (lines, offset of the first one)."""
  with open(path, "rb") as file:
    size = os.fstat(file.fileno()).st_size
    end = min(end, size)
    start = max(0, end - limit)
    file.seek(start)
    chunk = file.read(end - start)
  if start > 0:
    first = chunk.find(b"\n")
    if first < 0:
      return [], end
    start += first + 1
    chunk = chunk[first + 1:]
  parts = chunk.split(b"\n")
  if parts and not parts[-1]:
    parts.pop()
  if len(parts) > count:
    start += sum(len(part) + 1 for part in parts[:-count])
    parts = parts[-count:]
  return [part.decode(errors="replace") for part in parts], start


def file_tail(path, size):
  """Bytes after the last newline: a line still being written."""
  with open(path, "rb") as file:
    start = max(0, size - TAIL_BYTES)
    file.seek(start)
    chunk = file.read(size - start)
  return chunk[chunk.rfind(b"\n") + 1:]


def _plain(text):
  return [None, None, _clip(text)]


def _level_guess(text):
  head = text[:80].upper()
  for word, level in (("CRITICAL", "C"), ("FATAL", "C"), ("TRACEBACK", "E"), ("ERROR", "E"), ("EXCEPTION", "E"),
                      ("WARN", "W")):
    if word in head:
      return level
  return None


def swaglog_line(raw, daemon=None):
  """A swaglog JSON record as a viewer line, or None when it is not JSON or belongs to another daemon."""
  try:
    record = json.loads(raw)
  except ValueError:
    return None if daemon else _plain(raw)
  if not isinstance(record, dict):
    return None
  context = record.get("ctx") if isinstance(record.get("ctx"), dict) else {}
  source = context.get("daemon") or record.get("name") or ""
  if daemon is not None and source != daemon:
    return None
  message = record.get("msg", "")
  if not isinstance(message, str):
    message = json.dumps(message, separators=(",", ":"), default=str)
  if isinstance(record.get("exc_info"), str):
    message += "\n" + record["exc_info"].rstrip()
  created = record.get("created")
  level = LEVELS.get(str(record.get("level", "")).upper())
  text = message if daemon else f"{source}: {message}" if source else message
  return [round(created, 3) if isinstance(created, (int, float)) else None, level, _clip(text)]


# --- Readers ----------------------------------------------------------------------------------------------------

class Reader:
  """Pages through one source. tail opens it, follow returns what arrived since, older what came before."""

  def has_older(self):
    return False

  def tail(self, count, budget):
    raise NotImplementedError

  def follow(self, count, budget):
    """(lines, more, skipped lines or bytes)."""
    raise NotImplementedError

  def older(self, count, budget):
    """(lines, whether anything older remains)."""
    return [], False

  def close(self):
    pass


class FileReader(Reader):
  def __init__(self, path, parse=None):
    self.path = Path(path)
    self.parse = parse or (lambda raw: [None, _level_guess(raw), _clip(raw)])
    self.start = self.end = 0
    self.identity = None

  def _identity(self):
    info = os.stat(self.path)
    return info.st_dev, info.st_ino

  def _lines(self, raws):
    return [line for raw in raws if raw and (line := self.parse(raw)) is not None]

  def tail(self, count, budget):
    self.identity = self._identity()
    size = os.stat(self.path).st_size
    self.end = size - len(file_tail(self.path, size))
    raws, self.start = read_backward(self.path, self.end, max(budget * 4, TAIL_BYTES), count)
    return self._lines(raws)

  def follow(self, count, budget):
    try:
      identity = self._identity()
      size = os.stat(self.path).st_size
    except OSError:
      return [], False, 0
    if identity != self.identity or size < self.end:
      # Rotated or truncated: the new file is read from its start.
      self.identity, self.start, self.end = identity, 0, 0
    skipped = 0
    if size - self.end > budget * 64:
      # Far behind (a Bluetooth reader on a busy log): skip to recent output and say how much was left out.
      skipped = size - budget * 8 - self.end
      self.end += skipped
      raws, end, size = read_forward(self.path, self.end, budget, count + 1)
      raws = raws[1:]
    else:
      raws, end, size = read_forward(self.path, self.end, budget, count)
    self.end = end
    # More is waiting only when this page stopped at its limit, not when the rest is a line still being written.
    return self._lines(raws), len(raws) >= count or size - end >= budget, skipped

  def older(self, count, budget):
    if self.start <= 0:
      return [], False
    raws, self.start = read_backward(self.path, self.start, budget, count)
    return self._lines(raws), self.start > 0

  def has_older(self):
    return self.start > 0


class SwaglogReader(Reader):
  """swaglog.* files in the swaglog root, oldest first, read as one stream. daemon keeps one process's lines."""

  def __init__(self, root, daemon=None):
    self.root = Path(root)
    self.daemon = daemon
    self.current = None
    self.reader = None
    self.earlier = []

  def _files(self):
    return sorted(path for path in self.root.glob("swaglog.*") if _regular_file(path))

  def _parse(self, raw):
    return swaglog_line(raw, self.daemon)

  def tail(self, count, budget):
    files = self._files()
    if not files:
      return []
    self.current = files[-1]
    self.reader = FileReader(self.current, self._parse)
    lines = self.reader.tail(count, budget)
    self.earlier = [self.reader]
    # A filtered stream may need earlier files to fill the first page.
    for path in reversed(files[-4:-1]):
      if len(lines) >= count:
        break
      previous = FileReader(path, self._parse)
      lines = previous.tail(count - len(lines), budget) + lines
      self.earlier.insert(0, previous)
    return lines[-count:]

  def follow(self, count, budget):
    if self.reader is None:
      return self.tail(count, budget), False, 0
    lines, more, skipped = self.reader.follow(count, budget)
    if not more:
      newer = [path for path in self._files() if self.current is not None and path.name > self.current.name]
      if newer:
        self.current = newer[0]
        self.reader = FileReader(self.current, self._parse)
        self.reader.identity = self.reader._identity()
        self.earlier.append(self.reader)
        more = True
    return lines, more, skipped

  def has_older(self):
    return bool(self.earlier) and (self.earlier[0].start > 0 or any(path < self.earlier[0].path for path in self._files()))

  def older(self, count, budget):
    while self.earlier:
      reader = self.earlier[0]
      lines, remaining = reader.older(count, budget)
      if not remaining:
        self.earlier.pop(0)
        files = self._files()
        position = next((index for index, path in enumerate(files) if path == reader.path), 0)
        if position > 0:
          previous = FileReader(files[position - 1], self._parse)
          previous.identity = previous._identity()
          previous.start = os.stat(previous.path).st_size
          self.earlier.insert(0, previous)
      if lines:
        return lines, bool(self.earlier)
    return [], False


def _journal_priority(value):
  try:
    priority = int(value)
  except (TypeError, ValueError):
    return None
  return "C" if priority <= 2 else "E" if priority == 3 else "W" if priority == 4 else "I" if priority <= 6 else "D"


def journal_line(raw):
  try:
    entry = json.loads(raw)
  except ValueError:
    return None, None
  if not isinstance(entry, dict):
    return None, None
  message = entry.get("MESSAGE", "")
  if isinstance(message, list):
    message = bytes(value for value in message if isinstance(value, int) and 0 <= value < 256).decode(errors="replace")
  elif not isinstance(message, str):
    message = str(message)
  name = entry.get("SYSLOG_IDENTIFIER") or entry.get("_COMM") or ""
  try:
    when = round(int(entry["__REALTIME_TIMESTAMP"]) / 1e6, 3)
  except (KeyError, TypeError, ValueError):
    when = None
  return entry.get("__CURSOR"), [when, _journal_priority(entry.get("PRIORITY")), _clip(f"{name}: {message}" if name else message)]


def _run_lines(command, count):
  """Up to count stdout lines of a command, ending it when enough have arrived or after JOURNAL_TIMEOUT."""
  try:
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, errors="replace",
                               env={**os.environ, "LC_ALL": "C", "SYSTEMD_COLORS": "0"})
  except OSError:
    return []
  watchdog = Timer(JOURNAL_TIMEOUT, process.kill)
  watchdog.start()
  lines = []
  try:
    assert process.stdout is not None
    for line in process.stdout:
      lines.append(line.rstrip("\n"))
      if len(lines) >= count:
        break
  finally:
    watchdog.cancel()
    if process.poll() is None:
      process.kill()
    process.wait(2)
    if process.stdout is not None:
      process.stdout.close()
  return lines


class JournalReader(Reader):
  def __init__(self, selection):
    self.selection = list(selection)
    self.first = self.last = None

  def _command(self, *extra):
    return ["journalctl", "--no-pager", "--quiet", "-o", "json", *self.selection, *extra]

  def _parse(self, raws):
    pairs = [journal_line(raw) for raw in raws]
    return [(cursor, line) for cursor, line in pairs if line is not None]

  def tail(self, count, budget):
    pairs = self._parse(_run_lines(self._command("-n", str(count)), count))
    if pairs:
      self.first, self.last = pairs[0][0], pairs[-1][0]
    return [line for _, line in pairs]

  def follow(self, count, budget):
    if self.last is None:
      return self.tail(count, budget), False, 0
    pairs = self._parse(_run_lines(self._command(f"--after-cursor={self.last}"), count))
    used, lines = 0, []
    for cursor, line in pairs:
      used += len(line[2]) + 24
      if lines and used > budget:
        break
      lines.append(line)
      self.last = cursor
    return lines, len(lines) >= count or len(lines) < len(pairs), 0

  def older(self, count, budget):
    if self.first is None:
      return [], False
    pairs = self._parse(_run_lines(self._command(f"--cursor={self.first}", "--reverse"), count + 1))
    pairs = [pair for pair in pairs if pair[0] != self.first][:count]
    if not pairs:
      return [], False
    self.first = pairs[-1][0]
    return [line for _, line in reversed(pairs)], len(pairs) >= count

  def has_older(self):
    return self.first is not None


class SnapshotReader(Reader):
  """Follows a source that can only be read whole, such as a tmux pane, by matching the end of the last read."""
  ANCHOR = 6

  def __init__(self, fetch, parse=None):
    self.fetch = fetch
    self.parse = parse or (lambda raw: [None, None, _clip(raw)])
    self.previous = []

  def _read(self):
    lines = self.fetch()
    while lines and not lines[-1].strip():
      lines.pop()
    return lines

  def tail(self, count, budget):
    self.previous = self._read()
    return [self.parse(raw) for raw in self.previous[-count:]]

  def follow(self, count, budget):
    current = self._read()
    fresh = new_lines(self.previous, current, self.ANCHOR)
    self.previous = current
    skipped = max(0, len(fresh) - count)
    stamp = _now()
    lines = []
    for raw in fresh[-count:]:
      line = self.parse(raw)
      lines.append([line[0] if line[0] is not None else stamp, *line[1:]])
    return lines, False, skipped


def new_lines(previous, current, anchor=6):
  """Lines of current after the end of previous. A capture that shares nothing with the last one is new throughout."""
  if not previous:
    return current
  size = min(anchor, len(previous))
  tail = previous[-size:]
  for index in range(len(current) - size, -1, -1):
    if current[index:index + size] == tail:
      return current[index + size:]
  return current


def _tmux(socket, *arguments, timeout=2):
  if arguments[0] not in TMUX_COMMANDS:
    raise PermissionError("Companion reads the manager tmux session only")
  try:
    return subprocess.run(["tmux", "-S", str(socket), *arguments], capture_output=True, text=True, errors="replace",
                          timeout=timeout, check=True, env={**os.environ, "LC_ALL": "C.UTF-8"}).stdout
  except (OSError, subprocess.SubprocessError):
    return None


def manager_pane():
  """(socket, pane id) of the manager's tmux pane, or None."""
  if shutil.which("tmux") is None:
    return None
  for socket in sorted(glob.glob("/tmp/tmux-*/default")):
    try:
      if not stat.S_ISSOCK(os.stat(socket).st_mode):
        continue
    except OSError:
      continue
    listing = _tmux(socket, "list-panes", "-s", "-t", TMUX_SESSION, "-F", "#{window_index} #{pane_index} #{pane_id}")
    panes = []
    for row in (listing or "").splitlines():
      window, pane, identifier = (row.split(" ") + ["", "", ""])[:3]
      if window.isdecimal() and pane.isdecimal() and identifier.startswith("%"):
        panes.append((int(window), int(pane), identifier))
    if panes:
      return socket, min(panes)[2]
  return None


def tmux_fetcher(socket, pane, history=TMUX_HISTORY):
  def fetch():
    output = _tmux(socket, "capture-pane", "-p", "-e", "-J", "-t", pane, "-S", f"-{history}")
    if output is None:
      raise OSError("The manager tmux session is not running")
    return output.splitlines()
  return fetch


def _dmesg_line(raw):
  stamp, _, text = raw.partition(" ")
  try:
    when = round(datetime.fromisoformat(stamp.replace(",", ".")).timestamp(), 3)
  except ValueError:
    return [None, _level_guess(raw), _clip(raw)]
  return [when, _level_guess(text), _clip(text)]


def _dmesg_fetch():
  try:
    output = subprocess.run(["dmesg", "--time-format=iso"], capture_output=True, text=True, errors="replace",
                            timeout=2, check=True).stdout
  except (OSError, subprocess.SubprocessError):
    raise OSError("dmesg is unavailable") from None
  return output.splitlines()[-TMUX_HISTORY:]


# --- Discovery --------------------------------------------------------------------------------------------------

def _units():
  try:
    output = subprocess.run(["systemctl", "list-units", "--type=service", "--all", "--no-legend", "--plain"],
                            capture_output=True, text=True, timeout=2, check=True).stdout
  except (OSError, subprocess.SubprocessError):
    return []
  units = []
  for row in output.splitlines():
    name = row.split(" ", 1)[0]
    if name.startswith("bluepilot-terminal-") or not name.endswith(".service"):
      continue
    if name in UNIT_NAMES or name.startswith(UNIT_PREFIXES):
      units.append(name)
  return sorted(set(units))[:MAX_UNITS]


def _daemons(root):
  files = sorted(path for path in Path(root).glob("swaglog.*") if _regular_file(path))
  if not files:
    return []
  found = set()
  try:
    raws, _ = read_backward(files[-1], os.stat(files[-1]).st_size, 512 * 1024, 4000)
  except OSError:
    return []
  for raw in raws:
    try:
      context = json.loads(raw).get("ctx") or {}
    except (ValueError, AttributeError):
      continue
    daemon = context.get("daemon") if isinstance(context, dict) else None
    if isinstance(daemon, str) and daemon.replace("_", "").isalnum() and len(daemon) <= 32:
      found.add(daemon)
  known = [daemon for daemon in DAEMON_LABELS if daemon in found]
  return (known + sorted(found - set(known)))[:MAX_DAEMONS]


def discover():
  """Sources present on this comma, each a dict with id, label, group and a reader factory."""
  sources = []

  def add(identifier, label, group, factory, follow=True):
    sources.append({"id": identifier, "label": label, "group": group, "follow": follow, "open": factory})

  if (pane := manager_pane()) is not None:
    socket, identifier = pane
    add("manager", "Manager output", "live", lambda: SnapshotReader(tmux_fetcher(socket, identifier)))

  swaglog = _swaglog_root()
  if swaglog.is_dir() and any(_regular_file(path) for path in swaglog.glob("swaglog.*")):
    add("swaglog", "swaglog (all processes)", "openpilot", lambda: SwaglogReader(swaglog))
    daemons = _daemons(swaglog)
    # Panda's startup messages can be in a rotated file even while its log is quiet.
    if "pandad" not in daemons:
      daemons.append("pandad")
    for daemon in daemons:
      add(f"swaglog:{daemon}", DAEMON_LABELS.get(daemon, daemon), "openpilot",
          lambda daemon=daemon: SwaglogReader(swaglog, daemon))

  journal = shutil.which("journalctl") is not None
  if journal:
    add("kernel", "Kernel (dmesg)", "system", lambda: JournalReader(["-k", "-b"]))
    add("journal", "System journal", "system", lambda: JournalReader(["-b"]))
    for unit in _units():
      add(f"unit:{unit}", unit.removesuffix(".service"), "system", lambda unit=unit: JournalReader(["-b", "-u", unit]))
  elif shutil.which("dmesg") is not None:
    add("kernel", "Kernel (dmesg)", "system", lambda: SnapshotReader(_dmesg_fetch, _dmesg_line))

  crashes = _crash_root()
  if crashes.is_dir():
    files = sorted((path for path in crashes.iterdir() if _regular_file(path)), key=lambda path: path.stat().st_mtime, reverse=True)
    for path in files[:MAX_FILES]:
      add(f"crash:{path.name}", path.name, "crashes", lambda path=path: FileReader(path))

  seen = set()
  for pattern in LOG_FILE_PATTERNS:
    for name in sorted(glob.glob(pattern)):
      path = Path(name)
      if path in seen or not _regular_file(path) or len(seen) >= MAX_FILES:
        continue
      seen.add(path)
      add(f"file:{path}", path.name, "bluepilot", lambda path=path: FileReader(path))
  return sources


def crash_files():
  """Regular files in the crash log folder; symbolic links and folders are left alone."""
  crashes = _crash_root()
  if not crashes.is_dir():
    return []
  return [path for path in crashes.iterdir() if _regular_file(path)]
