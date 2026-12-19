"""BluePilot: Software > history on the comma four. The status first (what the comma runs, or the job's phase), return
to latest while an earlier commit runs, check origin, then a button per commit, newest first: the time and short hash
as the title, the marks and the subject underneath. A tap on one opens what checking it out changes, ending in the red
slider that starts it; the comma restarts when it's ready.

The same state and jobs as the comma 3X page (layouts/settings/history_dialog.py, lib/history_reader.py).
"""
from openpilot.bluepilot.system import software_history as sh
from openpilot.selfdrive.ui.bp.lib import history_reader as hr
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

REBOOT_ICON = "icons_mici/settings/device/reboot.png"


def commit_title(commit: dict) -> str:
  return f"{hr.when(commit['date']).lower()} {hr.short(commit['commit'])}"


def commit_value(commit: dict) -> str:
  marks = [label.lower() for label, _ in hr.marks(commit)]
  return ", ".join(marks + [commit["subject"]]) if marks else commit["subject"]


class HistoryMici(NavScroller):
  def __init__(self, reader: hr.HistoryReader | None = None):
    super().__init__()
    self._reader = reader or hr.HistoryReader()
    self._status = BigButton(tr("history"), "", scroll=True)
    self._return = BigButton(tr("return to latest"), "")
    self._return.set_click_callback(lambda: gui_app.push_widget(HistoryPlanMici(sh.RETURN, self._reader)))
    self._return.set_enabled(lambda: ui_state.is_offroad() and self._actions().get("return") is None)
    self._refresh = BigButton(tr("check origin"), "")
    self._refresh.set_click_callback(self._check_origin)
    self._refresh.set_enabled(lambda: ui_state.is_offroad() and self._actions().get("refresh") is None
                              and not hr.running((self._reader.data or {}).get("job")))
    self._more = BigButton(tr("show older"), "")
    self._more.set_click_callback(self._reader.more)
    self._rows: dict[str, BigButton] = {}
    self._shown: tuple = ()
    self._message = ""

  def _actions(self) -> dict:
    return (self._reader.data or {}).get("actions") or {}

  def _check_origin(self) -> None:
    self._message = hr.start(sh.REFRESH)
    self._reader.force()

  def show_event(self):
    super().show_event()
    self._message = ""
    self._reader.force()

  def _row(self, commit: dict) -> BigButton:
    button = BigButton(commit_title(commit), commit_value(commit))
    target = commit["commit"]
    button.set_click_callback(lambda: gui_app.push_widget(HistoryPlanMici(target, self._reader)))
    button.set_enabled(lambda: ui_state.is_offroad() and self._actions().get("checkout") is None and not commit.get("running"))
    return button

  def status(self) -> str:
    data = self._reader.data
    job, _ = hr.job_line((data or {}).get("job"))
    text, _ = hr.status_line(data)
    if self._message:
      return self._message
    if job and hr.running(data.get("job") if data else None):
      return job.lower()
    return text.lower()

  def _update_state(self):
    super()._update_state()
    if not self.is_visible:
      return
    self._reader.poll()
    data, commits = self._reader.data, self._reader.commits
    rolled = bool(data and (data.get("rollback") or data["running"]["detached"]))
    more = bool(data) and len(commits) < data["total"]
    shown = (rolled, more, tuple((c["commit"], c.get("running"), c.get("previous")) for c in commits))
    if shown != self._shown:
      self._shown = shown
      self._rows = {c["commit"]: self._row(c) for c in commits}
      self._scroller._items.clear()
      self._scroller.add_widgets([self._status, *([self._return] if rolled else []), self._refresh, *self._rows.values(),
                                  *([self._more] if more else [])])
    value = self.status()
    if self._status.get_value() != value:
      self._status.set_value(value)


class HistoryPlanMici(NavScroller):
  """What checking out a commit (or returning) changes, then the red slider that starts it."""

  def __init__(self, target: str, reader: hr.HistoryReader | None = None):
    super().__init__()
    self._target, self._list = target, reader
    self._plan = hr.PlanReader(target)
    self._shown: tuple = ()
    self._message = ""
    label = tr("slide to return") if target == sh.RETURN else tr("slide to check out")
    self._confirm = BigButton(label, "", gui_app.texture(REBOOT_ICON, 64, 64))
    self._confirm.set_click_callback(self._slide)
    self._confirm.set_enabled(lambda: self._plan.plan is not None and ui_state.is_offroad())

  def _slide(self) -> None:
    def go():
      if not ui_state.is_offroad():
        return
      action = sh.RETURN if self._target == sh.RETURN else sh.CHECKOUT
      self._message = hr.start(action, "" if action == sh.RETURN else self._target)
      if not self._message:
        if self._list is not None:
          self._list.force()
        gui_app.pop_widget()
    gui_app.push_widget(BigConfirmationDialog(tr("restart to switch"), gui_app.texture(REBOOT_ICON, 64, 64), go, red=True))

  def rows(self) -> list[BigButton]:
    if not self._plan.done:
      return [BigButton(tr("checking..."), "")]
    plan = self._plan.plan
    if plan is None:
      return [BigButton(self._plan.error or tr("can't check out"), tr("why it can't"), scroll=True)]
    to = plan["to"]
    rows = [BigButton(f"{hr.when(to['date']).lower()} {hr.short(to['commit'])}", to["subject"], scroll=True),
            BigButton(tr("panda"), {"reflash": tr("will be reflashed"), "unchanged": tr("unchanged"),
                                    "unknown": tr("can't tell yet")}[plan["panda"]])]
    rows += [BigButton(s["path"].removesuffix("_repo"), f"{hr.short(s['from']) or '-'} to {hr.short(s['to']) or '-'}")
             for s in plan["submodules"]]
    rows.append(BigButton(tr("{} commits").format(plan["commits"]), tr(plan["direction"])))
    rows += [BigButton(note, "", scroll=True) for note in plan["notes"]]
    if self._message:
      rows.append(BigButton(self._message, tr("why it didn't start"), scroll=True))
    return rows + [self._confirm]

  def _update_state(self):
    super()._update_state()
    shown = (self._plan.done, self._plan.error, self._message)
    if shown != self._shown:
      self._shown = shown
      self._scroller._items.clear()
      self._scroller.add_widgets(self.rows())
