"""Durable clip exports owned by the currently paired phone."""
from datetime import UTC, datetime
import json
from pathlib import Path
from stat import S_ISREG
from threading import Event, Lock, Thread

from bluepilot.backend.companion_download import ClipSpan, ENCODE_SLOT, onroad_sources, package_clip, package_onroad, validate_overlay
from bluepilot.system.bluetooth import bond, pairing, setup

RETENTION = 24 * 60 * 60
ACTIVE_LIMIT = 6
HISTORY_LIMIT = 12
ACTIVE = {"queued", "encoding", "ready"}
_WAKE = Event()
_START = Lock()
_WORKER = None


def _path(job_id, extension="json"):
  if type(job_id) is not int or not 0 < job_id < 1 << 24:
    raise ValueError("Invalid export identifier")
  return setup.STATE / "exports" / f"{job_id:06x}.{extension}"


def _read(path):
  try:
    data = json.loads(path.read_text())
    return data if isinstance(data, dict) else None
  except (OSError, ValueError):
    return None


def _write(job):
  target = _path(job["id"])
  target.parent.mkdir(mode=0o700, exist_ok=True)
  temp = _path(job["id"], "new")
  try:
    temp.write_text(json.dumps(job, separators=(",", ":")))
    temp.replace(target)
  finally:
    temp.unlink(missing_ok=True)


def _remove(job):
  for suffix in ("json", "mp4", "encoding.mp4"):
    _path(job["id"], suffix).unlink(missing_ok=True)


def _jobs(generation=None):
  """The exports of the phone with this generation, or of every paired phone. Removes those of forgotten phones."""
  now = datetime.now(UTC).timestamp()
  current = bond.generations()
  owned: dict[int, list] = {}
  for path in (setup.STATE / "exports").glob("*.json"):
    job = _read(path)
    if (job is None or type(job.get("id")) is not int or not 0 < job["id"] < 1 << 24 or path != _path(job["id"]) or
        type(job.get("created")) not in (int, float) or type(job.get("bond")) is not int or
        job.get("state") not in (ACTIVE | {"saved", "failed", "canceled"})):
      continue
    if (job["bond"] not in current and job["bond"] != generation) or now - job["created"] > RETENTION:
      _remove(job)
    else:
      if job["state"] in ("saved", "canceled"):
        _path(job["id"], "mp4").unlink(missing_ok=True)
      owned.setdefault(job["bond"], []).append(job)
  result = []
  for phone, jobs in owned.items():
    if generation is not None and phone != generation:
      continue
    jobs.sort(key=lambda item: (item["created"], item["id"]), reverse=True)
    history = [job for job in jobs if job["state"] not in ACTIVE]
    for job in history[HISTORY_LIMIT:]:
      _remove(job)
    result += [job for job in jobs if job["state"] in ACTIVE or job in history[:HISTORY_LIMIT]]
  result.sort(key=lambda item: (item["created"], item["id"]), reverse=True)
  return result


def _owned(job_id, generation):
  job = _read(_path(job_id))
  if job is None or job.get("bond") != generation or datetime.now(UTC).timestamp() - job.get("created", 0) > RETENTION:
    raise FileNotFoundError("Export is no longer available")
  return job


def _require_bond(identity):
  if not pairing.parked() or identity is None or not bond.trusted(identity):
    raise PermissionError("Park and pair before managing exports")
  return bond.generation(identity, initialize=True)


def _summary(job):
  span = ClipSpan(tuple(tuple(part) for part in job["parts"]), job["camera"])
  first, last = span.wire()[0][0], span.wire()[-1][0]
  return {
    "id": job["id"], "state": job["state"], "created": job["created"],
    "first": first, "last": last, "camera": span.camera, "drivingOverlay": job.get("units") is not None,
    "onroad": job.get("render") == "onroad",
    "duration": sum(end - start for _, start, end in span.parts) / 20,
  }


def submit(job_id, span, clip, identity, units, render=None):
  if render not in (None, "onroad") or (render and units):
    raise ValueError("Invalid export style")
  if render == "onroad":
    onroad_sources(span)
  validate_overlay(Path(clip), span, units)
  with pairing.pairing_lock():
    generation = _require_bond(identity)
    jobs = _jobs(generation)
    previous = next((job for job in jobs if job["id"] == job_id), None)
    if previous is not None:
      if (previous["parts"] != [list(part) for part in span.parts] or previous["camera"] != span.camera or
          bool(previous["units"]) != bool(units) or previous.get("render") != render):
        raise ValueError("This export identifier is already in use")
      job = previous
    else:
      # Each phone picks its own identifiers: never replace another paired phone's export
      if (other := _read(_path(job_id))) is not None and other.get("bond") in bond.generations():
        raise ValueError("This export identifier is already in use")
      if sum(job["state"] in ACTIVE for job in jobs) >= ACTIVE_LIMIT:
        raise ValueError("Save or remove a queued export before creating another")
      job = {
        "id": job_id, "bond": generation, "state": "queued", "created": datetime.now(UTC).timestamp(),
        "parts": span.parts, "camera": span.camera, "units": units,
      }
      if render:
        job["render"] = render
      _write(job)
  resume()
  return _summary(job)


def list_exports(identity):
  with pairing.pairing_lock():
    jobs = [_summary(job) for job in _jobs(_require_bond(identity))]
  resume()
  return {"revision": 1, "jobs": jobs}


def download_source(job_id, identity):
  with pairing.pairing_lock():
    generation = _require_bond(identity)
    ready_file(job_id, generation)
    return _owned(job_id, generation)["parts"][0][0]


def ready_file(job_id, generation):
  # Called with the pairing lock held, including when redeeming an HTTP grant.
  job = _owned(job_id, generation)
  path = _path(job_id, "mp4")
  if job["state"] != "ready" or not path.is_file():
    raise FileNotFoundError("Export is not ready")
  return path


def ready_storage(generation):
  # The paired storage report holds the pairing lock. Leave export history and files in place.
  now = datetime.now(UTC).timestamp()
  count = total = 0
  for path in (setup.STATE / "exports").glob("*.json"):
    job = _read(path)
    if (job is None or job.get("state") != "ready" or job.get("bond") != generation or
        type(job.get("created")) not in (int, float) or not 0 <= now - job["created"] <= RETENTION or
        type(job.get("id")) is not int or not 0 < job["id"] < 1 << 24 or path != _path(job["id"])):
      continue
    try:
      info = _path(job["id"], "mp4").lstat()
    except OSError:
      continue
    if S_ISREG(info.st_mode) and info.st_size > 0:
      count += 1
      total += info.st_size
  return {"count": count, "bytes": total}


def finish(job_id, identity, saved, *, expected_created=None):
  with pairing.pairing_lock():
    job = _owned(job_id, _require_bond(identity))
    if expected_created is not None and job["created"] != expected_created:
      raise FileNotFoundError("Export has changed")
    if saved and job["state"] in ("ready", "saved"):
      job["state"] = "saved"
    elif not saved and job["state"] in ACTIVE:
      job["state"] = "canceled"
    else:
      return
    _write(job)
    _path(job_id, "mp4").unlink(missing_ok=True)


def _take():
  with pairing.pairing_lock():
    try:
      jobs = _jobs()
    except PermissionError:
      return None
    # A single worker owns encoding in this service. An old encoding state
    # means the service stopped before it could commit its output.
    for job in reversed(jobs):
      if job["state"] not in ("queued", "encoding"):
        continue
      if job["state"] == "encoding" and _path(job["id"], "mp4").is_file():
        job["state"] = "ready"
        _write(job)
        continue
      job["state"] = "encoding"
      _write(job)
      return job
    return None


def _render(job):
  job_id = job["id"]
  work = _path(job_id, "encoding.mp4")
  final = _path(job_id, "mp4")

  def can_continue():
    if not pairing.parked():
      return False
    try:
      return job["bond"] in bond.generations() and _owned(job_id, job["bond"])["state"] == "encoding"
    except (OSError, ValueError):
      return False

  try:
    while can_continue():
      if ENCODE_SLOT.acquire(timeout=.25):
        try:
          work.unlink(missing_ok=True)
          span = ClipSpan(tuple(tuple(part) for part in job["parts"]), job["camera"])
          if job.get("render") == "onroad":
            package_onroad(span, work, can_continue=can_continue)
          else:
            package_clip(span.parts[0][0], work, span, job["units"], can_continue=can_continue)
        finally:
          ENCODE_SLOT.release()
        break
    with pairing.pairing_lock():
      if can_continue():
        work.replace(final)
        job["state"] = "ready"
        _write(job)
  except Exception:
    with pairing.pairing_lock():
      if can_continue():
        job["state"] = "failed"
        _write(job)
  finally:
    work.unlink(missing_ok=True)


def _worker():
  while True:
    _WAKE.wait()
    _WAKE.clear()
    while pairing.parked():
      job = _take()
      if job is None:
        break
      _render(job)


def resume():
  global _WORKER
  with _START:
    if _WORKER is None or not _WORKER.is_alive():
      _WORKER = Thread(target=_worker, name="companion-exports", daemon=True)
      _WORKER.start()
    _WAKE.set()
