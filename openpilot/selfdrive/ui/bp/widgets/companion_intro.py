"""The Companion page, shown once without being asked for.

It opens when the first-run walkthrough finishes, or, on a device that finished the walkthrough before Companion
existed (an upgrade), at the first boot that has Companion. It needs an AGNOS with the Bluetooth radio
(setup.available()). Closing the page, or the comma going onroad, counts as having shown it; it stays reachable
from Settings (Companion on the comma 3X, BluePilot > companion on the comma four).
"""
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import gui_app

INTRO_PARAM = "BPCompanionIntroShown"


def should_show(params: Params | None = None) -> bool:
  params = params or Params()
  try:
    if params.get_bool(INTRO_PARAM):
      return False
    from openpilot.bluepilot.system.bluetooth import setup
    return setup.available()
  except Exception:
    cloudlog.exception("Companion intro check failed")
    return False


def mark_shown(params: Params | None = None) -> None:
  try:
    (params or Params()).put_bool(INTRO_PARAM, True)
  except Exception:
    cloudlog.exception("Companion intro could not be marked shown")


def push_companion_intro_tici() -> None:
  """comma 3X: push it before the onboarding window, so it is under it and shows when the walkthrough pops."""
  if not should_show():
    return
  from openpilot.selfdrive.ui.bp.widgets.companion_setup_tici import CompanionSetupTici
  gui_app.push_widget(CompanionSetupTici(intro=True))


def push_companion_intro_mici() -> None:
  """comma four: its walkthrough pops everything above home when it finishes, so this goes on after it."""
  if not should_show():
    return
  from openpilot.selfdrive.ui.bp.widgets.companion_setup import CompanionSetup
  gui_app.push_widget(CompanionSetup(intro=True))
