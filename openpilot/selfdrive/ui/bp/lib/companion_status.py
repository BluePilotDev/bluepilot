"""What the comma's Companion page shows about connected phones and remote access, and the changes it makes.

No drawing here: the comma 3X panel (companion_panel.py) and the comma four page (companion_setup.py) both read it, and
the tests check it without a window. Remote access runs in bluepilot/system/companion_tailnet; this reads its record and
sets its params, as the phone's command 119 does (bluetooth/session.py).
"""
from dataclasses import dataclass

from openpilot.bluepilot.system.bluetooth import bond, links
from openpilot.bluepilot.system.companion_tailnet import tailnet
from openpilot.system.ui.lib.multilang import tr

GOOD, ACCENT, WARNING, DANGER, OFF = "good", "accent", "warning", "danger", "off"
LINK_NAMES = {links.BLUETOOTH: "Bluetooth", links.WIFI: "Wi-Fi", links.TAILSCALE: "Tailscale"}


@dataclass(frozen=True)
class Remote:
  enabled: bool
  state: str
  headline: str        # a few words, for the status chip and the section's subtitle
  short: str           # a few lower-case words, for the comma four's row
  detail: str          # one sentence, under the switch on the comma 3X
  tone: str
  sign_in_url: str     # only while the node waits for a sign-in
  address: str
  settings: bool       # a phone on the tailnet may change settings
  can_sign_out: bool   # the node holds a sign-in to forget


def remote(params, record: dict | None = None, now: float | None = None, has_login: bool | None = None) -> Remote:
  doc = tailnet.document(params, record, now)
  enabled, state = doc["enabled"], doc["state"]
  address, host = doc.get("address", ""), doc.get("hostname", "")
  login = tailnet.has_login() if has_login is None else has_login
  if doc["signOutPending"]:
    headline, short, tone = tr("Signing out"), tr("signing out"), WARNING
    detail = tr("The comma leaves your tailnet the next time it is parked.")
  elif not enabled:
    headline, short, tone = tr("Off"), tr("off"), OFF
    detail = (tr("Signed in before. Turn on to reconnect, or sign out to forget it.") if login else
              tr("Reach the parked comma from anywhere with Tailscale on your phone."))
  elif state == tailnet.CONNECTED:
    headline, short, tone = tr("Connected"), tr("connected"), GOOD
    detail = tr("On your tailnet as {} ({}).").format(host, address) if host else tr("On your tailnet at {}.").format(address)
  elif state == tailnet.SIGN_IN:
    headline, short, tone = tr("Sign in needed"), tr("sign in needed"), ACCENT
    detail = tr("Show the code and scan it with a phone signed in to Tailscale.")
  elif state == tailnet.APPROVAL:
    headline, short, tone = tr("Waiting for approval"), tr("awaiting approval"), WARNING
    detail = tr("Approve the comma in your Tailscale admin console.")
  elif state == tailnet.ERROR:
    headline, short, tone = tr("Error"), tr("error, retrying"), DANGER
    detail = doc.get("error") or tr("Remote access stopped. It tries again shortly.")
  elif state == tailnet.SIGNED_OUT:
    headline, short, tone = tr("Signed out"), tr("signed out"), OFF
    detail = tr("Turn on to sign in again.")
  elif state in (tailnet.PREPARING, tailnet.STARTING):
    headline, short, tone = tr("Starting"), tr("starting..."), WARNING
    detail = tr("Getting Tailscale ready.")
  else:
    headline, short, tone = tr("Parked only"), tr("parked only"), OFF
    detail = tr("Starts when the car is off.")
  return Remote(enabled, state, headline, short, detail, tone, doc.get("signInUrl", ""), address, doc["remoteSettings"],
                login or state in tailnet.ACTIVE_STATES)


def remote_blocked(parked: bool, bluetooth: bool) -> tuple[str, str] | None:
  """Why remote access can't be turned on now, in the order the owner meets it: a few lower-case words for the comma
  four's row and a sentence for the comma 3X's, or None when it can. Its grayed switch says this instead of "off"."""
  if not parked:
    return tr("car off to turn on"), tr("Turn the car off to turn on remote access.")
  if not bluetooth:
    return tr("turn on Bluetooth first"), tr("Turn on Bluetooth first. Remote access runs with the Companion service.")
  if not bond.paired():
    return tr("pair a phone first"), tr("Pair a phone first. Remote access needs a paired phone.")
  return None


def can_change_remote(parked: bool, bluetooth: bool) -> bool:
  """Remote access rides on the Companion service, which runs while Bluetooth is on, and it needs a paired phone."""
  return remote_blocked(parked, bluetooth) is None


def can_sign_out(params, parked: bool) -> bool:
  remote_state = remote(params)
  return parked and remote_state.can_sign_out and remote_state.state != tailnet.SIGNED_OUT and not params.get_bool(tailnet.SIGN_OUT)


def set_remote(params, enabled: bool) -> None:
  params.put_bool(tailnet.PARAM, enabled)


def set_remote_settings(params, enabled: bool) -> None:
  params.put_bool(tailnet.REMOTE_SETTINGS, enabled)


def sign_out(params) -> None:
  """Off, then the node logs out and forgets its sign-in (tailnetd)."""
  params.put_bool(tailnet.PARAM, False)
  params.put_bool(tailnet.SIGN_OUT, True)


def connected(phones: list[bond.Phone], now: float | None = None) -> dict[str, list[str]]:
  """Each paired phone connected now: its id and the links it uses, named, Bluetooth first."""
  order = list(LINK_NAMES)
  known = {phone.id for phone in phones}
  result: dict[str, list[str]] = {}
  for link in links.read(now):
    if link["phone"] in known:
      result.setdefault(link["phone"], []).append(link["via"])
  return {phone: [tr(LINK_NAMES[via]) for via in sorted(vias, key=order.index)] for phone, vias in result.items()}


def connected_summary(phones: list[bond.Phone], now: float | None = None) -> str:
  """'No phone connected', 'Sam's iPhone over Bluetooth' or '2 phones connected'."""
  live = connected(phones, now)
  if not live:
    return tr("No phone connected")
  if len(live) > 1:
    return tr("{} phones connected").format(len(live))
  phone_id, vias = next(iter(live.items()))
  place = next(index for index, phone in enumerate(phones) if phone.id == phone_id)
  name = phones[place].name or tr("Phone {}").format(place + 1)
  return tr("{} over {}").format(name, " + ".join(vias))
