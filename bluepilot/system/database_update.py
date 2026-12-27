"""BluePilot: "Update Database", in the Database Tuning settings (#807).

Downloads the Database Tuning database published for this build (the lateral library's core/database.py file_name(),
on its `database` branch), only while the car is off, and keeps it at PATH, outside the install folder, so a BluePilot
update does not remove it. The file is checked against its published SHA-256, then by the library itself
(read_database), and replaces the one kept only when the library would use it: a failure leaves the database in place
as it was. Car init reads PATH (sunnypilot/selfdrive/car/interfaces.py initialize_params, kept_path), so a new
database applies at the next car start; the library uses whichever is newer, the build's own or the one kept, and a
kept file car start refuses is removed (ford_lateral_support.record_start, remove_kept).

Nothing downloads by itself: only the button calls update(), off the UI thread.
"""
import hashlib
import os
import re
import tempfile
from datetime import datetime
from pathlib import Path
from time import monotonic

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths

URL = "https://raw.githubusercontent.com/BluePilotDev/bluepilot-lateral/database/"
PATH = (Path(Paths.comma_home()) if PC else Path("/data/bluepilot")) / "database.json"
TIMEOUT_S = 15.  # each connect and each read
DEADLINE_S = 60.  # the whole update: a server that drips can't hold "Updating..." for ever
MAX_BYTES = 4 * 1024 * 1024  # the database is tens of kilobytes; anything this big isn't it (the library's limit too)
TEMP_PREFIX = ".database-"
UPDATED, UP_TO_DATE, FAILED = "updated", "up to date", "failed"
_SHA256 = re.compile(rb"([0-9a-f]{64})(\s|$)")


def _library():
  """The library's downloaded database support, or None on a build whose library has none."""
  try:
    from opendbc.bluepilot_lateral.core import database
    return database
  except ImportError:
    return None


def day(date: str) -> str:
  """The day of a commit date in git's %cI form, in its own offset; text that isn't one is given back as it is."""
  try:
    return datetime.fromisoformat(date).date().isoformat()
  except ValueError:
    return date


def kept_path() -> str:
  """For car init: the database kept, or "" when there is none (the build's own is used, and nothing is logged)."""
  return str(PATH) if PATH.is_file() else ""


def remove_kept(path: Path | None = None) -> None:
  """Remove the database kept (PATH unless given), if there is one. Never raises."""
  try:
    (PATH if path is None else path).unlink(missing_ok=True)
  except Exception:
    pass


class _Failed(Exception):
  """An update that can't finish, with what to tell the driver."""


def _download(get, url: str, deadline: float) -> bytes:
  with get(url, timeout=TIMEOUT_S, stream=True) as r:
    if r.status_code == 404:
      raise _Failed("Not updated: no database is published for this BluePilot version yet.")
    if r.status_code >= 400:
      raise _Failed(f"Not updated: the server answered {r.status_code}. Try again later.")
    body = b""
    for chunk in r.iter_content(64 * 1024):
      body += chunk
      if len(body) > MAX_BYTES:
        raise _Failed("Not updated: the download is too big to be the database.")
      if monotonic() > deadline:
        raise _Failed("Not updated: the download took too long. Try again later.")
    return body


def _sha256(path: Path) -> str | None:
  """The file kept's SHA-256, or None when there is none or it can't be read (then it is replaced)."""
  try:
    return hashlib.sha256(path.read_bytes()).hexdigest()
  except OSError:
    return None


def _write(path: Path, body: bytes, database):
  """Write body beside path, check it with the library, and put it in place only when the library would use it.
  Returns the library's answer."""
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=TEMP_PREFIX, suffix=".json")
  try:
    with os.fdopen(fd, "wb") as f:
      f.write(body)
      f.flush()
      os.fsync(f.fileno())  # on disk before it replaces the file kept: a power cut leaves one or the other, whole
    checked = database.read_database(tmp)
    if checked.source == database.DOWNLOADED:
      os.replace(tmp, path)
      try:  # the rename itself on disk, best effort
        dir_fd = os.open(path.parent, os.O_RDONLY)
        try:
          os.fsync(dir_fd)
        finally:
          os.close(dir_fd)
      except OSError:
        pass
    return checked
  finally:
    if os.path.exists(tmp):
      os.remove(tmp)


def update(params=None, get=None, path: Path = PATH) -> tuple[str, str]:
  """The button's work, run off the UI thread: (UPDATED, UP_TO_DATE or FAILED, what to tell the driver). Never raises.
  get: requests.get (tests pass their own)."""
  try:
    return _update(params, get, path)
  except Exception as e:  # a full or read-only disk: the database in place stays as it was
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("BluePilot: database update failed")
    except Exception:
      pass
    return FAILED, f"Not updated: {type(e).__name__}. Try again later."


def _update(params, get, path: Path) -> tuple[str, str]:
  if params is None:
    from openpilot.common.params import Params
    params = Params()
  if not params.get_bool("IsOffroad"):
    return FAILED, "Not updated: park and turn the car off first. The database updates only while the car is off."
  database = _library()
  if database is None:
    return FAILED, "Not updated: this BluePilot version can't use a downloaded database."
  if get is None:
    import requests
    get = requests.get

  path.parent.mkdir(parents=True, exist_ok=True)
  for left in path.parent.glob(TEMP_PREFIX + "*.json"):  # an earlier update stopped part way (a power cut)
    left.unlink(missing_ok=True)
  deadline = monotonic() + DEADLINE_S
  url = URL + database.file_name()
  try:
    published = _SHA256.match(_download(get, url + ".sha256", deadline))
    if published is None:
      return FAILED, "Not updated: the published checksum can't be read. Try again later."
    expected = published.group(1).decode()
    if _sha256(path) == expected:  # the file kept is the one published: still the library's to judge
      checked = database.read_database(path)
      if checked.source != database.DOWNLOADED:
        remove_kept(path)
    else:
      body = _download(get, url, deadline)
      if hashlib.sha256(body).hexdigest() != expected:
        return FAILED, "Not updated: the download doesn't match its checksum. Try again later."
      checked = _write(path, body, database)
      if checked.source == database.DOWNLOADED:
        return UPDATED, f"Updated: the database of {day(checked.date)} ({checked.commit[:7]}) is used from the next car start."
  except _Failed as e:
    return FAILED, str(e)
  except OSError as e:  # no route, DNS, a timeout (requests' errors are OSErrors)
    return FAILED, f"Not updated: no internet, or the server can't be reached ({type(e).__name__}). Try again later."
  if checked.source == database.DOWNLOADED:
    return UP_TO_DATE, "Already up to date: this is the database published for this BluePilot version."
  if checked.reason == database.NOT_NEWER:
    return UP_TO_DATE, "Already up to date: this BluePilot version has the newest database."
  return FAILED, f"Not updated: {checked.reason}."
