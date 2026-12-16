"""The comma's Wi-Fi from the paired phone: the Companion's Wi-Fi panel, parked, and changed over Bluetooth only.

The phone reads the networks in range and the saved ones (session.WIFI, wifi_networks.snapshot). Each change is one of:
join a network (a new one with its password, or a saved one), forget a saved network, or put the saved networks in
order. It arrives sealed (session.WIFI_CHANGE and WIFI_MORE, as the phone hotspot is saved, so a password never travels
in the clear), and nothing happens until the driver allows it on the comma's screen. The request waits APPROVAL_SECONDS
for an answer; then the change runs in the background and the phone reads how it went (session.WIFI_RESULT). One
change at a time, from any phone. A session over Wi-Fi cannot make changes: a change to the comma's Wi-Fi could cut
the link that carries it.

The screen sees the request through two files in setup.STATE, as the terminal's approval does (terminal.py):
wifi-request names the change and the phone, never the password, and the screen writes its answer to wifi-answer. The
password stays in the Companion service's memory and is dropped once the change has run.
"""
from contextlib import suppress
from dataclasses import dataclass, field
import json
import secrets
from threading import Lock, Thread
import time

from bluepilot.system import wifi_networks
from bluepilot.system.bluetooth import bond, link_log, pairing, phone_hotspot, setup



def _request_file():
  return setup.STATE / "wifi-request"


def _answer_file():
  return setup.STATE / "wifi-answer"


APPROVAL_SECONDS = 60
# How long a finished change's outcome stays readable, for a phone that reconnected meanwhile
KEEP_SECONDS = 300
MAX_ORDER = 64
DECISIONS = ("allow", "deny")
WAITING, APPLYING, DONE, FAILED, DENIED, EXPIRED, CANCELLED = ("waiting", "applying", "done", "failed", "denied", "expired",
                                                               "cancelled")
FINISHED = (DONE, FAILED, DENIED, EXPIRED, CANCELLED)
PREFERRED = "WifiFavoriteSSID"


def _favorite(params):
  try:
    value = params.get(PREFERRED) if params is not None else None
  except Exception:  # a build without the param
    return ""
  if isinstance(value, bytes):
    value = value.decode("utf-8", "replace")
  return (value or "").strip("\x00")


def _address():
  from bluepilot.backend.network.utils import get_wifi_ip

  return get_wifi_ip()


@dataclass
class Change:
  token: int
  key: str
  phone: str
  action: str
  ssid: str = ""
  password: str | None = None
  hidden: bool = False
  order: tuple[str, ...] = ()
  until: float = 0.0
  state: str = WAITING
  error: str = ""
  reason: str = ""
  detail: dict = field(default_factory=dict)
  finished: float = 0.0

  def public(self, clock):
    value = {"token": self.token, "state": self.state, "action": self.action, "ssid": self.ssid or None}
    if self.action == "order":
      value["count"] = len(self.order)
    if self.state == WAITING:
      value["seconds"] = max(0, round(self.until - clock()))
    if self.error:
      value["error"] = self.error
      value["reason"] = self.reason
    return {**value, **self.detail}


def parse_change(value):
  """The change the phone asked for, checked, or ValueError."""
  if not isinstance(value, dict):
    raise ValueError("Invalid Wi-Fi change")
  action = value.get("action")
  if action == "connect" and set(value) <= {"action", "ssid", "password", "hidden"}:
    password, hidden = value.get("password"), value.get("hidden", False)
    if not (password is None or isinstance(password, str)) or not isinstance(hidden, bool):
      raise ValueError("Invalid Wi-Fi change")
    wifi_networks.validate_ssid(value.get("ssid"))
    return {"action": action, "ssid": value["ssid"], "password": password, "hidden": hidden}
  if action == "forget" and set(value) == {"action", "ssid"}:
    wifi_networks.validate_ssid(value["ssid"])
    return {"action": action, "ssid": value["ssid"]}
  if action == "order" and set(value) == {"action", "ssids"}:
    ssids = value["ssids"]
    if not isinstance(ssids, list) or not 0 < len(ssids) <= MAX_ORDER or len(set(ssids)) != len(ssids):
      raise ValueError("Invalid Wi-Fi order")
    for ssid in ssids:
      wifi_networks.validate_ssid(ssid)
    return {"action": action, "order": tuple(ssids)}
  raise ValueError("Invalid Wi-Fi change")


class Requests:
  """The one change at a time that waits for the screen or is running, and the outcomes kept for the phones to read."""

  def __init__(self, manager_factory=wifi_networks.NetworkManager, clock=time.monotonic, sleep=time.sleep, address=_address,
               lease=None, start=None):
    self._factory = manager_factory
    self._clock = clock
    self._sleep = sleep
    self._address = address
    self._lease = lease
    self._start = start or (lambda target, *args: Thread(target=target, args=args, name="companion-wifi-change", daemon=True).start())
    self._lock = Lock()
    self._changes: dict[int, Change] = {}
    self._scan = None

  def _wifi_lease(self):
    if self._lease is not None:
      return self._lease
    from bluepilot.system.bluetooth.hotspot import WIFI_LEASE

    return WIFI_LEASE

  def _prune(self):
    now = self._clock()
    for token in [token for token, change in self._changes.items() if change.state in FINISHED and now - change.finished > KEEP_SECONDS]:
      del self._changes[token]

  def latest(self, phone):
    """This phone's last change, if any is still kept: a phone that reconnects picks up where it was."""
    with self._lock:
      self._prune()
      mine = [change for change in self._changes.values() if change.phone == phone]
      return mine[-1].public(self._clock) if mine else None

  def read(self, phone, params, scan=False):
    """The document for the Wi-Fi panel."""
    preferred = _favorite(params)
    try:
      with self._factory() as manager:
        device = manager.device()
        if scan:
          self._scan = self._clock(), manager.last_scan(device)
          manager.request_scan(device)
        document = wifi_networks.snapshot(manager, preferred, phone_hotspot.CONNECTION_ID)
        started = self._scan
        document["scanning"] = (started is not None and self._clock() - started[0] < wifi_networks.SCAN_SECONDS and
                                manager.last_scan(device) == started[1])
    except (OSError, EOFError, ValueError, ImportError):
      return {"error": "The comma could not read its Wi-Fi."}
    if document["current"] and document["current"]["state"] == "connected":
      document["current"]["address"] = self._address()
    document["change"] = self.latest(phone)
    return document

  def submit(self, phone, value, params):
    """Ask the screen to allow a change: {"token", "state": "waiting", "seconds"}, or {"error", "code"}."""
    change = parse_change(value)
    if change["action"] == "connect" and change["password"] is not None:
      with suppress(OSError, EOFError, ImportError), self._factory() as manager:
        if any(network.ssid == change["ssid"] and network.id == phone_hotspot.CONNECTION_ID for network in manager.saved()):
          return {"error": "This is the phone hotspot the comma joins while driving. Change it in Device › Phone hotspot.",
                  "code": "phone_hotspot"}
    with self._lock, pairing.pairing_lock():
      self._prune()
      if any(other.state in (WAITING, APPLYING) for other in self._changes.values()):
        return {"error": "The comma is already busy with a Wi-Fi change. Answer it on the comma's screen, or wait for it to finish.",
                "code": "busy"}
      token = secrets.randbelow(0xffffff) + 1
      while token in self._changes:
        token = secrets.randbelow(0xffffff) + 1
      pending = Change(token, secrets.token_hex(16), phone, change["action"], change.get("ssid", ""), change.get("password"),
                       change.get("hidden", False), change.get("order", ()), self._clock() + APPROVAL_SECONDS)
      _answer_file().unlink(missing_ok=True)
      setup.put(_request_file(), json.dumps({"key": pending.key, "until": pending.until, "boot": setup.read(setup.BOOT_ID), "phone": phone,
                                     "action": pending.action, "ssid": pending.ssid, "count": len(pending.order)}))
      self._changes[token] = pending
      result = pending.public(self._clock)
    link_log.note(f"Wi-Fi change ({pending.action}) waiting for the comma's screen")
    self._start(self._run, pending, params)
    return result

  def result(self, phone, token):
    with self._lock:
      change = self._changes.get(token)
      if change is None or change.phone != phone:
        return {"error": "The comma no longer has this Wi-Fi change.", "code": "unknown"}
      return change.public(self._clock)

  def cancel(self, phone, token):
    with self._lock:
      change = self._changes.get(token)
      if change is None or change.phone != phone:
        return {"error": "The comma no longer has this Wi-Fi change.", "code": "unknown"}
      if change.state == WAITING:
        self._finish(change, CANCELLED)
        self._withdraw(change)
      return change.public(self._clock)

  def _finish(self, change, state, error="", reason=""):
    change.state, change.error, change.reason = state, error, reason
    change.finished = self._clock()
    change.password = None

  def _withdraw(self, change):
    """Take the request off the screen."""
    with pairing.pairing_lock():
      with suppress(ValueError, KeyError, TypeError):
        if json.loads(setup.read(_request_file())).get("key") == change.key:
          _request_file().unlink(missing_ok=True)
      if setup.read(_answer_file()).partition(":")[0] == change.key:
        _answer_file().unlink(missing_ok=True)

  def _decision(self, change):
    with pairing.pairing_lock():
      key, _, decision = setup.read(_answer_file()).partition(":")
    return decision if key == change.key else None

  def _run(self, change, params):
    while True:
      decision = self._decision(change)
      with self._lock:
        if change.state != WAITING:
          return  # cancelled by the phone
        if decision == "deny":
          self._finish(change, DENIED, "The change was declined on the comma.", "denied")
        elif decision != "allow" and (self._clock() >= change.until or not pairing.parked()):
          self._finish(change, EXPIRED, "Nobody answered on the comma's screen in time.", "expired")
        elif decision == "allow":
          change.state = APPLYING
      if change.state != WAITING:
        break
      self._sleep(.2)
    self._withdraw(change)
    if change.state != APPLYING:
      link_log.note(f"Wi-Fi change ({change.action}) {change.state}")
      return
    try:
      detail = self._apply(change, params)
      with self._lock:
        change.detail = detail
        self._finish(change, DONE)
      link_log.note(f"Wi-Fi change ({change.action}) done")
    except wifi_networks.WifiError as error:
      with self._lock:
        self._finish(change, FAILED, str(error), error.reason)
      link_log.note(f"Wi-Fi change ({change.action}) failed: {error.reason}")
    except (OSError, EOFError, ValueError, ImportError) as error:
      with self._lock:
        self._finish(change, FAILED, "The comma could not change its Wi-Fi.", "failed")
      link_log.note(f"Wi-Fi change ({change.action}) failed: {type(error).__name__}")

  def _apply(self, change, params):
    if not pairing.parked():
      raise wifi_networks.WifiError("The car started before the change was made.", "not_parked")
    with self._factory() as manager:
      if change.action == "connect":
        if self._wifi_lease().locked():
          raise wifi_networks.WifiError("The comma is using its Wi-Fi for a transfer. Try again when it finishes.", "busy")
        wifi_networks.connect(manager, change.ssid, change.password, change.hidden, clock=self._clock, sleep=self._sleep)
        wifi_networks.hold(change.ssid)
        return {"address": self._address()}
      if change.action == "forget":
        removed = wifi_networks.forget(manager, change.ssid)
        if any(network.id == phone_hotspot.CONNECTION_ID for network in removed):
          phone_hotspot.STATE_FILE.unlink(missing_ok=True)
        if _favorite(params) == change.ssid:
          params.put(PREFERRED, "")
        if wifi_networks.held() == change.ssid:
          wifi_networks.release_hold()
        return {}
      wifi_networks.set_order(manager, list(change.order))
      params.put(PREFERRED, change.order[0])
      wifi_networks.release_hold()
      return {}


REQUESTS = Requests()


# The comma's screen (openpilot/selfdrive/ui/bp/widgets/companion_wifi.py)

def pending_request():
  """The change waiting on the screen: {"key", "action", "ssid", "count", "phone"}, or None."""
  if not pairing.parked():
    return None
  try:
    value = json.loads(setup.read(_request_file()))
    if (value["boot"] != setup.read(setup.BOOT_ID) or not isinstance(value["until"], (int, float)) or time.monotonic() >= value["until"]
        or not isinstance(value["key"], str) or len(value["key"]) != 32 or value["action"] not in ("connect", "forget", "order")):
      return None
    return {"key": value["key"], "action": value["action"], "ssid": str(value.get("ssid") or ""), "count": int(value.get("count") or 0),
            "phone": str(value.get("phone") or "")}
  except (ValueError, KeyError, TypeError):
    return None


def requesting_phone(request):
  """The asking phone's name as the comma's list shows it, or "" if unknown."""
  for place, phone in enumerate(bond.listing()):
    if request.get("phone") and phone.id == request["phone"]:
      return phone.name or f"Phone {place + 1}"
  return ""


def answer(key, decision):
  if decision not in DECISIONS:
    return False
  with pairing.pairing_lock():
    request = pending_request()
    if not key or request is None or request["key"] != key:
      return False
    setup.put(_answer_file(), f"{key}:{decision}")
    _request_file().unlink(missing_ok=True)
    return True
