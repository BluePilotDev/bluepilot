"""
The JetLink settings both BluePilot settings menus show (TICI and MICI): the link selector and the charge-phone
toggle. Changeable offroad only: the link moves the USB-C port between the comma and a host, and modeld decides at
its start whether the big model may join.

It offers JetLink's three modes: Off, USB (a Jetson, Mac or PC, or an Android phone through a USB 3 hub: JetLink's
Android app uses the USB mode) and iOS (an iPhone or iPad). The phones are experimental upstream. A value the selector
does not offer shows no selection rather than a wrong one, and is left alone until the user picks another.
"""
from openpilot.bluepilot import jetlink_adapter

LINK_PARAM = jetlink_adapter.KEYS.link
CHARGE_PHONE_PARAM = jetlink_adapter.KEYS.charge_phone
# the selector's buttons, by JetlinkLink value (jetlink_adapter.SELECTABLE_MODES)
LINK_LABELS = {0: "Off", 1: "USB", 2: "iOS"}

TITLE = "Big Model Link (JetLink)"
DESCRIPTION = " ".join((
  "Run the big driving model on a device running JetLink on the comma's USB-C port.",
  "USB: a Jetson, Mac or PC, or an Android phone through a USB 3 hub. iOS: an iPhone or iPad. Phones are experimental.",
  "The comma must be powered from the car harness, not that port.",
  "Turning the link on turns ADB off, over USB and the network; SSH and the Companion app still work.",
  "Change offroad only.",
))
# JetLink will not take the USB port from ADB (jetlink_adapter.ADB): both menus ask first, and the ADB toggle is locked
ADB_PROMPT = "JetLink needs the USB port. Turn ADB off?"
ADB_LOCKED = "Off while JetLink holds the USB port"

CHARGE_PHONE_TITLE = "JetLink: Charge Phone"
CHARGE_PHONE_DESCRIPTION = " ".join((
  "Let a phone running JetLink charge from the comma's USB-C port.",
  "Charging the phone draws extra power through the comma, and a supply that can't carry it restarts the comma.",
  "Use it only on harness power. Change offroad only.",
))


def read_link(params) -> int:
  """JetlinkLink, or 0 when it is unset or unreadable."""
  try:
    return int(params.get(LINK_PARAM, return_default=True) or 0)
  except Exception:
    return 0


def selected_index(params) -> int:
  """The selector's button for the stored value; -1 (none) for a value it does not offer."""
  mode = read_link(params)
  return jetlink_adapter.SELECTABLE_MODES.index(mode) if mode in jetlink_adapter.SELECTABLE_MODES else -1


def adb_locked(params) -> bool:
  """The ADB toggle shows off and is locked: the stored link holds the USB port."""
  return jetlink_adapter.holds_port(read_link(params))


def lock_adb(params, show) -> bool:
  """The ADB toggle's lock, asked each frame it is drawn: adb_locked(), with the toggle shown off through `show` and
  ADB turned off here when it is still on (jetlinkd's guard does not run without a usable JetLink)."""
  if not adb_locked(params):
    return False
  jetlink_adapter.turn_adb_off(params)
  show(False)
  return True


def adb_description(params, description: str) -> str:
  """The comma 3X ADB toggle's description, with ADB_LOCKED first while it is locked."""
  return f"<b>{ADB_LOCKED}.</b><br><br>{description}" if adb_locked(params) else description


def asks_adb_off(params, index: int) -> bool:
  """Does button `index` need ADB_PROMPT first: it holds the USB port and ADB is on. Yes is write_link(adb_off=True);
  No writes nothing."""
  modes = jetlink_adapter.SELECTABLE_MODES
  return 0 <= index < len(modes) and jetlink_adapter.holds_port(modes[index]) and params.get_bool(jetlink_adapter.ADB)


def write_link(params, index: int, offroad: bool, adb_off: bool = False) -> bool:
  """Store the selector's button `index`, offroad only, with ADB turned off first when `adb_off`. True when written.
  A new mode also clears JetlinkProgress: a failure from the old mode says nothing about the new one."""
  if not offroad or not 0 <= index < len(jetlink_adapter.SELECTABLE_MODES):
    return False
  if adb_off:
    params.put_bool(jetlink_adapter.ADB, False, block=True)
  mode = jetlink_adapter.SELECTABLE_MODES[index]
  changed = mode != read_link(params)
  params.put(LINK_PARAM, mode)
  if changed:
    params.remove(jetlink_adapter.KEYS.progress)
  return True
