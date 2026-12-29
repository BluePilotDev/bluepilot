"""The Companion phones paired with this device: up to MAX_PHONES, each with its own saved credential.

Every phone shares the comma's Bluetooth service UUID (its advertisement and GATT service) and holds its own 32-byte
secret, so a reconnect proof names the phone that made it. Each phone has its own files beside the credential:

- bond-<id>.json: the credential, readable only by the Companion service (root).
- bond-<id>.generation: who owns exports and download grants, readable without the credential.
- bond-<id>.terminal: the generation the driver approved the terminal for, always.
- phone-<id>.json: the phone's name as the app sent it and when it paired, readable by the comma's UI.

A phone paired before there could be more than one keeps the files it had (bond.json, bond.generation, bond.terminal
and phone.json) as the LEGACY phone, so nobody pairs again. bond.service holds the shared service UUID for the comma's
UI, which opens pairing windows and can't read a credential; the Companion service writes it (publish_service).

The comma's UI forgets a phone by removing its files, which needs no permission to read the secret.
"""
from collections.abc import Callable, Iterable
import hmac
import json
from dataclasses import dataclass, field
from datetime import UTC, datetime
from pathlib import Path
import re
import secrets
import tempfile
from uuid import UUID, uuid4

from bluepilot.system.bluetooth import first_boot, pairing, setup

MAX_PHONES = 3
BOND_FILE = setup.STATE / "bond.json"
# The legacy phone's name as the app sent it. Readable by the UI, which can't read the bond itself; removed with the bond.
PHONE_FILE = setup.STATE / "phone.json"
MAX_PHONE_NAME = 40
LEGACY = "legacy"
_ID = re.compile(r"[0-9a-f]{16}")


@dataclass(frozen=True)
class Bond:
  service: UUID
  secret: bytes
  # Which saved phone this is: set on credentials read from disk. Two Bonds are the same phone when service and secret
  # match, so an id plays no part in comparing them.
  id: str = field(default="", compare=False)

  def payload(self):
    return {"service": str(self.service), "secret": self.secret.hex()}


@dataclass(frozen=True)
class Phone:
  """A paired phone as the comma's UI sees it, without its credential."""
  id: str
  name: str
  paired: float


def _root() -> Path:
  return BOND_FILE.parent


def _service_file() -> Path:
  return _root() / "bond.service"


def _files(phone_id: str) -> tuple[Path, Path, Path, Path]:
  """The phone's credential, generation, terminal approval and public record."""
  if phone_id == LEGACY:
    return BOND_FILE, BOND_FILE.with_suffix(".generation"), BOND_FILE.with_suffix(".terminal"), PHONE_FILE
  if not _ID.fullmatch(phone_id):
    raise ValueError("Invalid phone")
  root = _root()
  return (root / f"bond-{phone_id}.json", root / f"bond-{phone_id}.generation", root / f"bond-{phone_id}.terminal",
          root / f"phone-{phone_id}.json")


def _ids() -> list[str]:
  """Every paired phone's id. Needs no permission to read a credential."""
  ids = [LEGACY] if BOND_FILE.is_file() else []
  for path in sorted(_root().glob("bond-*.json")):
    phone_id = path.name[len("bond-"):-len(".json")]
    if _ID.fullmatch(phone_id) and path.is_file():
      ids.append(phone_id)
  return ids


def _paired_time(phone_id: str) -> float:
  credential, _, _, record = _files(phone_id)
  try:
    paired = json.loads(record.read_text()).get("paired")
    if isinstance(paired, (int, float)):
      return float(paired)
  except (OSError, ValueError, AttributeError):
    pass
  try:
    return credential.stat().st_mtime
  except OSError:
    return 0.0


def _read(phone_id: str) -> Bond | None:
  try:
    data = json.loads(_files(phone_id)[0].read_text())
    secret = bytes.fromhex(data["secret"])
    return Bond(UUID(data["service"]), secret, phone_id) if len(secret) == 32 else None
  except (OSError, ValueError, TypeError, KeyError):
    return None


def phones() -> tuple[Bond, ...]:
  """Every saved phone's credential, the earliest paired first. Only the Companion service can read them."""
  ids = sorted(_ids(), key=_paired_time)
  return tuple(value for value in (_read(phone_id) for phone_id in ids) if value is not None)


def trusted(value: Bond | None) -> bool:
  return value is not None and value in phones()


def prover(candidates: "Bond | Iterable[Bond]", tag_for: Callable[[bytes], bytes], tag: bytes) -> Bond | None:
  """The saved phone whose secret made a reconnect proof's tag, or None. Every candidate is checked."""
  match = None
  for value in (candidates,) if isinstance(candidates, Bond) else tuple(candidates):
    if hmac.compare_digest(tag_for(value.secret), tag):
      match = value
  return match


def paired() -> bool:
  """A phone is paired. Needs no permission to read a credential."""
  return bool(_ids())


def _phone_id(value: Bond) -> str:
  for saved in phones():
    if saved == value:
      return saved.id
  raise PermissionError("Pair before using this phone's saved access")


def listing() -> list[Phone]:
  """The paired phones for the comma's UI, the earliest paired first."""
  result = []
  for phone_id in _ids():
    try:
      name = json.loads(_files(phone_id)[3].read_text()).get("name", "")
    except (OSError, ValueError, AttributeError):
      name = ""
    result.append(Phone(phone_id, name if isinstance(name, str) else "", _paired_time(phone_id)))
  return sorted(result, key=lambda phone: phone.paired)


def _write_private(path: Path, payload: dict) -> None:
  # NamedTemporaryFile creates the credential with mode 0600 before any data is written.
  with tempfile.NamedTemporaryFile(mode="w", dir=_root(), delete=False) as file:
    temporary = Path(file.name)
    json.dump(payload, file)
  try:
    temporary.replace(path)
  finally:
    temporary.unlink(missing_ok=True)


def _write_public(path: Path, text: str) -> None:
  with tempfile.NamedTemporaryFile(mode="w", dir=_root(), delete=False) as file:
    temporary = Path(file.name)
    file.write(text)
  try:
    temporary.chmod(0o644)
    temporary.replace(path)
  finally:
    temporary.unlink(missing_ok=True)


def pairing_service() -> UUID:
  """The service UUID a new pairing window offers: the comma's own once a phone is paired, so every phone finds the
  same advertisement. Refuses a window while MAX_PHONES are paired, or before the Companion service has recorded the
  shared UUID for a phone paired by an older version."""
  ids = _ids()
  if len(ids) >= MAX_PHONES:
    raise PermissionError(f"Forget a phone before pairing another: {MAX_PHONES} are paired")
  if not ids:
    return uuid4()
  try:
    return UUID(_service_file().read_text().strip())
  except (OSError, ValueError) as error:
    raise PermissionError("Bluetooth is still starting") from error


def publish_service() -> None:
  """Records the comma's service UUID where the UI can read it. Run by the Companion service, under the pairing lock."""
  saved = phones()
  path = _service_file()
  if not saved:
    path.unlink(missing_ok=True)
    return
  if setup.read(path) != str(saved[0].service):
    _write_public(path, str(saved[0].service))


def generation(value: Bond, *, initialize: bool = False) -> int:
  # A download grant may be checked without access to the credential (generations).
  # Hold the pairing lock when issuing a grant or replacing the credential.
  credential, path, _, _ = _files(_phone_id(value))
  if credential.is_file():
    try:
      return UUID(path.read_text()).int
    except FileNotFoundError:
      if initialize:
        created = uuid4()
        _write_public(path, str(created))
        return created.int
    except (OSError, ValueError) as error:
      raise PermissionError("Pairing generation unavailable") from error
  raise PermissionError("Pair before granting media access")


def generations() -> set[int]:
  """Every paired phone's generation, read without access to a credential. A phone that has none yet owns nothing;
  one that can't be read raises, so nothing of that phone's is taken for a forgotten phone's and removed."""
  result = set()
  for phone_id in _ids():
    try:
      result.add(UUID(_files(phone_id)[1].read_text()).int)
    except FileNotFoundError:
      continue
    except (OSError, ValueError) as error:
      raise PermissionError("Pairing generation unavailable") from error
  return result


def terminal_approval_path(value: Bond) -> Path:
  return _files(_phone_id(value))[2]


def enroll(service: UUID, *, retire: "Callable[[tuple[Bond, ...]], Bond | None] | None" = None,
           during_first_boot: bool = False) -> Bond:
  """Saves a new phone. retire picks, from the phones saved before, the pairing phone's own earlier pairing, which
  is forgotten once the new one is saved."""
  with pairing.pairing_lock():
    if during_first_boot and not first_boot.parked():
      raise PermissionError("Pair with the car off")
    saved = phones()
    if len(_ids()) >= MAX_PHONES:
      raise PermissionError(f"Forget a phone before pairing another: {MAX_PHONES} are paired")
    if saved and saved[0].service != service:
      raise PermissionError("Pairing code is for another comma")
    phone_id = secrets.token_hex(8)
    value = Bond(service, secrets.token_bytes(32), phone_id)
    credential, path, approval, record = _files(phone_id)
    for leftover in (path, approval, record):
      leftover.unlink(missing_ok=True)
    # Wall time, kept across reboots, orders the list; a clock that jumps only reorders it
    now = datetime.now(UTC).timestamp()
    _write_public(record, json.dumps({"paired": now}))
    _write_private(credential, {**value.payload(), "paired": now})
    if not saved:
      _write_public(_service_file(), str(service))
    elif retire is not None and (earlier := retire(saved)) is not None:
      _remove(earlier.id)
  return value


def _remove(phone_id: str) -> None:
  credential, path, approval, record = _files(phone_id)
  # The credential goes first: once it is gone the phone is no longer trusted, whatever else is left.
  credential.unlink(missing_ok=True)
  for leftover in (approval, path, record):
    leftover.unlink(missing_ok=True)
  if not _ids():
    _service_file().unlink(missing_ok=True)


def forget(value: Bond) -> None:
  """Forgets one phone, as its own app asks. The other phones stay paired."""
  with pairing.pairing_lock():
    for saved in phones():
      if saved == value:
        _remove(saved.id)


def revoke(phone_id: str | None = None) -> None:
  """Forgets one phone by its id, or every phone, from the comma's UI.
  The device UI can remove the files without permission to read a secret."""
  with pairing.pairing_lock():
    if setup.read(pairing.PARAMS / "IsOffroad") != "1":
      raise PermissionError("Park the comma before forgetting a phone")
    for current in _ids():
      if phone_id is None or current == phone_id:
        _remove(current)


def clean_phone_name(raw: bytes) -> str:
  text = raw.decode("utf-8", errors="replace")
  text = "".join(char if char.isprintable() else " " for char in text)
  return " ".join(text.split())[:MAX_PHONE_NAME]


def set_phone_name(value: Bond, raw: bytes) -> None:
  name = clean_phone_name(raw)
  with pairing.pairing_lock():
    try:
      phone_id = _phone_id(value)
    except PermissionError as error:
      raise PermissionError("Pair before naming the phone") from error
    record = _files(phone_id)[3]
    try:
      current = json.loads(record.read_text())
      if not isinstance(current, dict):
        current = {}
    except (OSError, ValueError):
      current = {}
    current.pop("name", None)
    if name:
      current["name"] = name
    if current:
      _write_public(record, json.dumps(current))
    else:
      record.unlink(missing_ok=True)
