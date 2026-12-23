"""BluePilot: the Software repairs' frame cases for ui_frames_child.py (the 3X Repair & Utilities, Reset to Origin and
Submodules pages, and the comma four's repair & tools, reset and submodules pages). A module of their own keeps the
child under the large-file limit. Imported by the child after raylib is set up.
"""
import os

PNG_DIR = os.environ.get("BP_UI_FRAMES_PNG")


MODULES = [{"name": n, "path": n, "url": f"github.com/example/{n}", "pinned": "c94c58e3" + "0" * 32,
            "checkedOut": "c94c58e3" + "0" * 32, "state": "current", "dirty": False, "pinnedPresent": True}
           for n in ("opendbc_repo", "panda", "jetlink_repo", "msgq_repo", "rednose_repo", "teleoprtc_repo",
                     "tinygrad_repo", "openpilot/sunnypilot/neural_network_data")]
PREVIEW = {"branch": "bp-dev", "url": "github.com/example/bluepilot", "head": "c0ffee12" + "0" * 32,
           "target": "5a1e0c4b" + "0" * 32, "ahead": 2, "behind": 3, "changed": 3, "staged": True}


def draw_tici_repairs(layout, draw, attempt, snap) -> None:
  """The 3X Repair & Utilities page's repairs in each state, the Reset to Origin page in each phase (and a hold that
  starts the reset), and the Submodules page's cards."""
  from unittest import mock
  from openpilot.bluepilot.system import software_repair as sr
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.selfdrive.ui.bp.layouts.settings import reset_dialog as rd
  from openpilot.selfdrive.ui.bp.layouts.settings import submodules_dialog as sd
  from openpilot.selfdrive.ui.bp.layouts.settings import utilities_dialog as ud
  from openpilot.selfdrive.ui.bp.lib import software_cards as sc
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app, MouseEvent, MousePos

  now = st.wall_time()
  differs = [dict(m) for m in MODULES]
  differs[1].update(state="differs", checkedOut="2d71f0b1" + "0" * 32, dirty=True)
  job = {"state": sr.RUNNING, "step": "Repairing file ownership", "started": now, "finished": None, "error": "", "result": {}}
  repairs = {
    "all clear": (sc.RepairData(MODULES, None, None), False),
    "update downloaded, a submodule differs": (sc.RepairData(differs, None, None), True),
    "repairing": (sc.RepairData(differs, None, {**job, "action": sr.OWNERSHIP}, busy=True), True),
    "reset failed": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "state": sr.FAILED, "finished": now,
                                                    "error": "Origin didn't answer within 30 s"}), False),
    "prebuilt, submodules syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, prebuilt=True,
                                                    busy=True), False),
  }

  class Reader:
    def __init__(self, data):
      self.data = data

    def poll(self, offroad=True):
      pass

    def force(self):
      pass

  for case, (data, downloaded) in repairs.items():
    def run_repairs(case=case, data=data, downloaded=downloaded):
      ui_state.params.put_bool("UpdateAvailable", downloaded, block=True)  # block: _rows() reads it back below
      page = ud.UtilitiesDialog()
      gui_app.push_widget(page)
      try:
        page._repairs = Reader(data)  # ty: ignore[invalid-assignment]
        draw(page, 2, last_frame=lambda: snap(f"repair {case}"))
        jobs = {job for _, job in page._targets}
        rows = page._rows()
        if [r.job for r in rows] != [ud.RESTART, ud.OWNERSHIP, ud.DISCARD, ud.SYNC, ud.REBUILD, ud.RESET]:
          raise AssertionError([r.job for r in rows])
        want = {r.job for r in rows if r.enabled}
        if {j for j in jobs if j in {r.job for r in rows}} != want:
          raise AssertionError(f"pressable {jobs}, want {want}")
        if (ud.DISCARD in want) != (downloaded and not data.busy):
          raise AssertionError(f"Discard {'on' if ud.DISCARD in want else 'off'} with downloaded={downloaded}")
        if data.repair_job and data.repair_job["action"] == sr.OWNERSHIP and \
           next(r for r in rows if r.job == ud.OWNERSHIP).detail != "Repairing file ownership...":
          raise AssertionError("the running repair isn't on its row")
        if data.prebuilt and ud.REBUILD in want:
          raise AssertionError("Rebuild offered on a prebuilt build")
      finally:
        gui_app.pop_widget()
        ui_state.params.remove("UpdateAvailable")
    attempt(f"settings/software repair, {case}", run_repairs)

  preview = {"action": sr.PREVIEW, "state": sr.DONE, "step": "", "started": now, "finished": now, "error": "",
             "result": PREVIEW}
  reset = {"action": sr.RESET, "state": sr.RUNNING, "step": "Saving a backup", "started": now, "finished": None,
           "error": "", "result": {"branch": PREVIEW["branch"], "target": PREVIEW["target"],
                                   "backup": "bp-backup/2026-12-11-214000"}}
  phases = {
    "asking": (None, False, set()),
    "ready": (preview, False, {rd.CANCEL, rd.HOLD}),
    "ready, matches origin": ({**preview, "result": {**PREVIEW, "ahead": 0, "behind": 0, "changed": 0, "staged": False}},
                              False, {rd.CANCEL, rd.HOLD}),
    "origin unreachable": ({**preview, "state": sr.FAILED, "error": "Could not resolve github.com"}, False,
                           {rd.CANCEL, rd.RETRY}),
    "resetting": (reset, True, set()),
    "reset failed": ({**reset, "state": sr.FAILED, "error": "git reset failed"}, True, {rd.CANCEL}),
    "rebooting": ({**reset, "state": sr.DONE, "step": "Rebooting"}, True, set()),
  }
  for case, (job_state, resetting, want) in phases.items():
    def run_reset(case=case, job_state=job_state, resetting=resetting, want=want):
      with mock.patch.object(rd.sr, "start"), mock.patch.object(rd.sr, "job", return_value=job_state):
        page = rd.ResetDialog()
        gui_app.push_widget(page)
        try:
          page._requested_at, page._resetting = now - 1, resetting
          draw(page, 2, last_frame=lambda: snap(f"reset {case}"))
          names = {name for _, name in page._targets}
          if names != want:
            raise AssertionError(f"{page.phase}: buttons {names}, want {want}")
        finally:
          gui_app.pop_widget()
    attempt(f"settings/software reset, {case}", run_reset)

  def hold_to_reset():
    clock = [1000.0]  # a quarter second a frame
    with mock.patch.object(rd.sr, "start") as start, mock.patch.object(rd.sr, "job", return_value=preview), \
         mock.patch.object(rd.time, "monotonic", lambda: clock[0]):
      page = rd.ResetDialog()
      gui_app.push_widget(page)
      try:
        page._requested_at = now - 1
        draw(page, 2)
        start.reset_mock()
        hold = page._hold_rect()
        assert hold is not None, "no Hold to Reset when ready"
        pos = MousePos(hold.x + hold.width / 2, hold.y + hold.height / 2)
        for i in range(12):  # held for 12 frames, 3 s by the patched clock
          gui_app.mouse_events.append(MouseEvent(pos, 0, i == 0, False, True, clock[0]))
          try:
            draw(page, 1)
          finally:
            gui_app.mouse_events.clear()
          clock[0] += 0.25
          if i == 6 and start.called:
            raise AssertionError("the reset started before the hold finished")
        start.assert_called_once_with(sr.RESET, PREVIEW["target"])
      finally:
        gui_app.pop_widget()
  attempt("settings/software reset, hold starts the reset", hold_to_reset)

  submodule_cases = {
    "all current": (MODULES, None),
    "one differs": (differs, None),
    "syncing": (differs, {"state": "running", "target": "all", "started": now, "finished": None, "error": ""}),
  }
  for case, (modules, sync) in submodule_cases.items():
    def run_submodules(case=case, modules=modules, sync=sync):
      with mock.patch.object(sd.submodules, "listing", return_value={"submodules": modules, "job": sync}):
        page = sd.SubmodulesDialog()
        gui_app.push_widget(page)
        try:
          page._read()
          page._read_at = float("inf")
          draw(page, 2, last_frame=lambda: snap(f"submodules {case}"))
          targets = {t for _, t in page._targets}
          want = set() if sync else {m["path"] for m in modules if m["state"] != "current"}
          if want:
            want.add("all")
          if targets != want:
            raise AssertionError(f"Sync on {targets}, want {want}")
        finally:
          gui_app.pop_widget()
    attempt(f"settings/software submodules, {case}", run_submodules)


def mici_one_line(button, what: str) -> None:
  """A comma four button's value on one line, as tall as a one-word value: a wrapped value shrinks the button's title."""
  width, value = button._subtitle_width_hint(), button.get_value()
  if width <= 0:
    raise AssertionError(f"{what} not drawn")
  height = button._sub_label.get_content_height(width)
  button._sub_label.set_text("Off")
  try:
    if height > button._sub_label.get_content_height(width):
      raise AssertionError(f"{what} {value!r} wraps")
  finally:
    button._sub_label.set_text(value)


def snap_buttons(draw, snap, name: str, buttons) -> None:
  """Each comma four button on its own, for a look at the saved frames (a page's list shows only the first)."""
  import raylib_nb as rl

  if not PNG_DIR:
    return
  for i, button in enumerate(buttons):
    draw(button, 1, rect=rl.Rectangle(0, 0, button.rect.width, button.rect.height),
         last_frame=lambda i=i: snap(f"{name} {i}"))


def draw_mici_repairs(layout, draw, attempt, snap) -> None:
  """The comma four's repairs on its repair & tools page in each state (with the Software panel's value for each), the
  reset page in each phase and its slider starting the reset, and the submodules page; every value on one line."""
  from unittest import mock
  from openpilot.bluepilot.system import software_repair as sr
  from openpilot.bluepilot.system.updated import status as st
  from openpilot.bluepilot.system import github_key as gk
  from openpilot.selfdrive.ui.bp.lib import github_key_jobs as kj
  from openpilot.selfdrive.ui.bp.lib import software_cards as sc
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import repair_mici as rm
  from openpilot.selfdrive.ui.bp.mici.layouts.settings import utilities_mici as um
  from openpilot.selfdrive.ui.mici.widgets.button import BigButton
  from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app
  real_push = gui_app.push_widget

  class Reader:
    def __init__(self, data):
      self.data = data

    def poll(self, offroad=True):
      pass

    def force(self):
      pass

  now = st.wall_time()
  differs = [dict(m) for m in MODULES]
  differs[1].update(state="differs", checkedOut="2d71f0b1" + "0" * 32, dirty=True)
  differs[3].update(state="missing", checkedOut="")
  job = {"state": sr.RUNNING, "step": "Repairing file ownership", "started": now, "finished": None, "error": "", "result": {}}
  free = {rm.RESTART, sr.OWNERSHIP, sr.REBUILD, sr.RESET}
  repairs = {  # data, an update downloaded, the enabled buttons, {button: value}
    "all clear": (sc.RepairData(MODULES, None, None), False, free,
                  {rm.SYNC: "8 of 8 current", sr.DISCARD: "none downloaded"}),
    "update downloaded, submodules differ": (sc.RepairData(differs, None, None), True, free | {sr.DISCARD, rm.SYNC},
                                             {rm.SYNC: "2 out of sync", sr.DISCARD: "ready to install"}),
    "repairing": (sc.RepairData(differs, None, {**job, "action": sr.OWNERSHIP}, busy=True), True, {rm.RESTART},
                  {sr.OWNERSHIP: "repairing..."}),
    "ownership fixed": (sc.RepairData(MODULES, None, {**job, "action": sr.OWNERSHIP, "state": sr.DONE, "finished": now,
                                                      "result": {"paths": 1204}}), False, free,
                        {sr.OWNERSHIP: "fixed 1204 files"}),
    "resetting": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "step": "Syncing submodules"}, busy=True),
                  False, {rm.RESTART}, {sr.RESET: "syncing..."}),
    "reset failed": (sc.RepairData(MODULES, None, {**job, "action": sr.RESET, "state": sr.FAILED, "finished": now,
                                                   "error": "Origin didn't answer within 30 s"}), False, free,
                     {sr.RESET: "reset failed"}),
    "prebuilt, submodules syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, prebuilt=True,
                                                   busy=True), False, {rm.RESTART},
                                     {sr.REBUILD: "came prebuilt", rm.SYNC: "syncing..."}),
  }
  for case, (data, downloaded, enabled, values) in repairs.items():
    def run_repairs(case=case, data=data, downloaded=downloaded, enabled=enabled, values=values):
      ui_state.params.put_bool("UpdateAvailable", downloaded, block=True)  # block: _rows() reads it back below
      with mock.patch.object(kj.github_key_jobs, "state", return_value=gk.KeyState(on_device=True, kept=True)):
        page = um.UtilitiesMici()
        page._reader = page._repairs._reader = Reader(data)  # ty: ignore[invalid-assignment]
        real_push(page)
        try:
          draw(page, 20, last_frame=lambda: snap(f"repair mici {case}"))  # past the push animation
          buttons = page._repairs.buttons
          if list(buttons) != list(rm.REPAIRS) or page._scroller._items[:len(buttons)] != list(buttons.values()):
            raise AssertionError(f"repairs {list(buttons)}")
          on = {job for job, button in buttons.items() if button.enabled}
          if on != enabled:
            raise AssertionError(f"enabled {sorted(on)}, want {sorted(enabled)}")
          for job, value in values.items():
            if buttons[job].get_value() != value:
              raise AssertionError(f"{job} reads {buttons[job].get_value()!r}, want {value!r}")
          for job, button in buttons.items():
            mici_one_line(button, job)
          snap_buttons(draw, snap, f"repair mici {case}", buttons.values())
          summary = rm.summary(data, False, now)
          if data.repair_job and summary == "reset, rebuild, key":
            raise AssertionError(f"the Software panel misses the repair: {summary!r}")
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
          ui_state.params.remove("UpdateAvailable")
    attempt(f"settings/software repair mici, {case}", run_repairs)

  preview = {"action": sr.PREVIEW, "state": sr.DONE, "step": "", "started": now, "finished": now, "error": "",
             "result": PREVIEW}
  reset = {"action": sr.RESET, "state": sr.RUNNING, "step": "Saving a backup", "started": now, "finished": None,
           "error": "", "result": {"branch": PREVIEW["branch"], "target": PREVIEW["target"],
                                   "backup": "bp-backup/2026-12-11-214000"}}
  phases = {  # job, resetting, the status, the buttons after it
    "asking": (None, False, "asking origin...", []),
    "ready": (preview, False, "origin 5a1e0c4", ["local commits", "changed files", "downloaded update", "kept",
                                                 "removed work", "slide to reset"]),
    "ready, matches origin": ({**preview, "result": {**PREVIEW, "ahead": 0, "behind": 0, "changed": 0, "staged": False}},
                              False, "origin 5a1e0c4", ["nothing to remove", "kept", "removed work", "slide to reset"]),
    "origin unreachable": ({**preview, "state": sr.FAILED, "error": "Could not resolve github.com"}, False,
                           "origin unreachable", ["Could not resolve github.com", "try again"]),
    "resetting": (reset, True, "saving backup...", []),
    "reset failed": ({**reset, "state": sr.FAILED, "error": "git reset failed"}, True, "reset failed",
                     ["git reset failed", "backup branch"]),
    "rebooting": ({**reset, "state": sr.DONE, "step": "Rebooting"}, True, "rebooting...", []),
  }
  for case, (job_state, resetting, status, rows) in phases.items():
    def run_reset(case=case, job_state=job_state, resetting=resetting, status=status, rows=rows):
      with mock.patch.object(rm.sr, "start"), mock.patch.object(rm.sr, "job", return_value=job_state):
        page = rm.ResetMici()
        real_push(page)
        try:
          page._requested_at, page._resetting, page._read_at = now - 1, resetting, 0.0
          draw(page, 20, last_frame=lambda: snap(f"reset mici {case}"))
          items = [b for b in page._scroller._items if isinstance(b, BigButton)]
          if items[0] is not page._status or [b.text for b in items[1:]] != rows:
            raise AssertionError(f"{page.phase}: {[getattr(b, 'text', b) for b in items]}, want {rows}")
          if page._status.get_value() != status:
            raise AssertionError(f"{page.phase}: status {page._status.get_value()!r}, want {status!r}")
          for button in items:
            if not getattr(button, "_scroll", False):
              mici_one_line(button, button.text)
          snap_buttons(draw, snap, f"reset mici {case}", items)
          if "slide to reset" in rows and not page._confirm.enabled:
            raise AssertionError("slide to reset is off while parked")
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software reset mici, {case}", run_reset)

  def slide_starts_reset():
    with mock.patch.object(rm.sr, "start") as start, mock.patch.object(rm.sr, "job", return_value=preview):
      page = rm.ResetMici()
      real_push(page)
      try:
        page._requested_at, page._read_at = now - 1, 0.0
        draw(page, 20)
        start.reset_mock()
        pushed: list = []
        gui_app.push_widget = pushed.append  # ty: ignore[invalid-assignment]
        try:
          tap = page._confirm._click_callback
          assert tap is not None, "slide to reset has no tap action"
          tap()
        finally:
          gui_app.push_widget = real_push
        if len(pushed) != 1 or not isinstance(pushed[0], BigConfirmationDialog):
          raise AssertionError(f"slide to reset pushed {pushed}")
        start.assert_not_called()
        pushed[0]._confirm_callback()
        start.assert_called_once_with(sr.RESET, PREVIEW["target"])
        if not page._resetting:
          raise AssertionError("the page didn't move on to the reset")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
  attempt("settings/software reset mici, slider starts the reset", slide_starts_reset)

  submodule_cases = {  # data, the enabled rows, sync all's value
    "all current": (sc.RepairData(MODULES, None, None), set(), "8 of 8 current"),
    "two differ": (sc.RepairData(differs, None, None), {"all", differs[1]["path"], differs[3]["path"]}, "2 out of sync"),
    "syncing": (sc.RepairData(differs, {"state": "running", "target": "all"}, None, busy=True), set(), "syncing..."),
  }
  for case, (data, enabled, value) in submodule_cases.items():
    def run_submodules(case=case, data=data, enabled=enabled, value=value):
      page = rm.SubmodulesMici()
      page._reader = Reader(data)  # ty: ignore[invalid-assignment]
      real_push(page)
      try:
        draw(page, 20, last_frame=lambda: snap(f"submodules mici {case}"))
        if list(page._rows) != [m["path"] for m in data.modules or []]:
          raise AssertionError(f"rows {list(page._rows)}")
        on = {path for path, row in page._rows.items() if row.enabled} | ({"all"} if page._sync_all.enabled else set())
        if on != enabled:
          raise AssertionError(f"enabled {sorted(on)}, want {sorted(enabled)}")
        if page._sync_all.get_value() != value:
          raise AssertionError(f"sync all reads {page._sync_all.get_value()!r}, want {value!r}")
        for button in (page._sync_all, *page._rows.values()):
          mici_one_line(button, button.text)
        snap_buttons(draw, snap, f"submodules mici {case}", (page._sync_all, *page._rows.values()))
        calls = []
        with mock.patch.object(rm.submodules, "start", calls.append):
          for row in page._rows.values():
            if row.enabled:
              tap = row._click_callback
              assert tap is not None
              tap()
        if calls != [p for p in page._rows if p in enabled]:
          raise AssertionError(f"taps synced {calls}")
      finally:
        gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"settings/software submodules mici, {case}", run_submodules)
