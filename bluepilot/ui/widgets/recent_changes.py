"""Open the installed BluePilot release notes in the shared fullscreen Changes view."""
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.ui.bp.lib import update_notes as un
from openpilot.selfdrive.ui.bp.widgets.update_alert_bp import UpdateChangesPage
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr


def show_recent_changes(version: str | None = None) -> bool:
  version = version or un.read_bp_version(BASEDIR)
  if not version or ui_state.is_onroad():
    return False

  release = un.read_bp_release(BASEDIR, version)
  notes = un.UpdateNotes(bp_to=version, bp=(release,) if release is not None else ())
  params = Params()
  page = UpdateChangesPage(lambda: notes, title=tr("Recent Changes"), show_tabs=False,
                           on_close=lambda: params.put("BPLastSeenVersion", version, block=True))
  gui_app.push_widget(page)
  return True


class RecentChangesManager:
  """Automatically show the installed release notes after a version change."""

  def __init__(self):
    self._shown = False
    self._bp_version = un.read_bp_version(BASEDIR)
    self._params = Params()

  def should_show(self) -> bool:
    return not self._shown and bool(self._bp_version) and self._bp_version != self._params.get("BPLastSeenVersion")

  def show_if_needed(self) -> None:
    # Wait until the home screen is the top of the stack.
    if self.should_show() and len(gui_app._nav_stack) == 1:
      self._shown = show_recent_changes(self._bp_version)
