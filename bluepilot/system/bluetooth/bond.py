"""A single saved Companion credential for this device."""
import json
from dataclasses import dataclass
from pathlib import Path
import secrets
import tempfile
from uuid import UUID, uuid4

from bluepilot.system.bluetooth import pairing, setup

BOND_FILE = setup.STATE / "bond.json"
# The paired phone's name as the app sent it. Readable by the UI, which can't read the bond itself; removed with the bond.
PHONE_FILE = setup.STATE / "phone.json"
MAX_PHONE_NAME = 40


@dataclass(frozen=True)
class Bond:
  service: UUID
  secret: bytes

  def payload(self):
    return {"service": str(self.service), "secret": self.secret.hex()}


def saved() -> Bond | None:
  try:
    data = json.loads(BOND_FILE.read_text())
    secret = bytes.fromhex(data["secret"])
    return Bond(UUID(data["service"]), secret) if len(secret) == 32 else None
  except (OSError, ValueError, TypeError, KeyError):
    return None


def _generation_file() -> Path:
  return BOND_FILE.with_suffix(".generation")


def terminal_approval_path() -> Path:
  return BOND_FILE.with_suffix(".terminal")


def generation(*, initialize: bool = False) -> int:
  # A download grant may be checked without access to the credential.
  # Hold the pairing lock when issuing a grant or replacing the credential.
  path = _generation_file()
  if BOND_FILE.is_file():
    try:
      return UUID(path.read_text()).int
    except FileNotFoundError:
      if initialize:
        value = uuid4()
        with tempfile.NamedTemporaryFile(mode="w", dir=setup.STATE, delete=False) as file:
          temporary = Path(file.name)
          file.write(str(value))
        try:
          temporary.chmod(0o644)
          temporary.replace(path)
        finally:
          temporary.unlink(missing_ok=True)
        return value.int
    except (OSError, ValueError) as error:
      raise PermissionError("Pairing generation unavailable") from error
  raise PermissionError("Pair before granting media access")


def enroll(service: UUID) -> Bond:
  value = Bond(service, secrets.token_bytes(32))
  with pairing.pairing_lock():
    with tempfile.NamedTemporaryFile(mode="w", dir=setup.STATE, delete=False) as file:
      temporary = Path(file.name)
      json.dump(value.payload(), file)
    try:
      terminal_approval_path().unlink(missing_ok=True)
      _generation_file().unlink(missing_ok=True)
      PHONE_FILE.unlink(missing_ok=True)
      temporary.replace(BOND_FILE)
    finally:
      temporary.unlink(missing_ok=True)
  return value


def forget(value: Bond) -> None:
  with pairing.pairing_lock():
    if saved() == value:
      terminal_approval_path().unlink(missing_ok=True)
      _generation_file().unlink(missing_ok=True)
      PHONE_FILE.unlink(missing_ok=True)
      BOND_FILE.unlink(missing_ok=True)


def revoke() -> None:
  # The device UI can remove the file without permission to read its secret.
  with pairing.pairing_lock():
    if setup.read(pairing.PARAMS / "IsOffroad") != "1":
      raise PermissionError("Park the comma before forgetting a phone")
    terminal_approval_path().unlink(missing_ok=True)
    _generation_file().unlink(missing_ok=True)
    PHONE_FILE.unlink(missing_ok=True)
    BOND_FILE.unlink(missing_ok=True)


def clean_phone_name(raw: bytes) -> str:
  text = raw.decode("utf-8", errors="replace")
  text = "".join(char if char.isprintable() else " " for char in text)
  return " ".join(text.split())[:MAX_PHONE_NAME]


def set_phone_name(value: Bond, raw: bytes) -> None:
  name = clean_phone_name(raw)
  with pairing.pairing_lock():
    if saved() != value:
      raise PermissionError("Pair before naming the phone")
    if name:
      setup.put(PHONE_FILE, json.dumps({"name": name}))
    else:
      PHONE_FILE.unlink(missing_ok=True)


def phone_name() -> str:
  """The paired phone's name, or "" when none was sent or no phone is paired."""
  if not BOND_FILE.is_file():
    return ""
  try:
    name = json.loads(PHONE_FILE.read_text()).get("name", "")
  except (OSError, ValueError, AttributeError):
    return ""
  return name if isinstance(name, str) else ""
