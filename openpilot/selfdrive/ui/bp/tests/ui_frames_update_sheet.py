"""The comma four home's update chip and the sheet it opens, for ui_frames_child.py (a separate file keeps that one
under the 120 KB limit): in each updater state, the home with its chip and the sheet over it, drawn for real.

Each case checks what a look at the frame would: the chip says what chip() says for that state and sits on the
version's second line, right of the commit and inside the screen; the sheet's buttons are the ones buttons() gives,
each inside the screen and below the area a swipe down starts in, with no two overlapping."""


import itertools


def draw_update_sheet(family: str, layout, draw, attempt, updater_state, states, snap=lambda name: None) -> None:
  if family != "mici":
    return
  from openpilot.selfdrive.ui.bp.mici.layouts import home as bp_home
  from openpilot.selfdrive.ui.bp.mici.layouts import update_sheet as us
  from openpilot.system.ui.lib.application import gui_app
  from openpilot.system.ui.widgets.nav_widget import NavWidget

  home = layout._home_layout
  panel = getattr(layout._settings_layout, "software_panel", None)
  if panel is None:
    raise AssertionError("the settings layout has no software_panel for the sheet's More")
  if home._software_panel is not panel:
    raise AssertionError("main didn't give the home the Software panel")
  width, height = gui_app.width, gui_app.height

  for name in states:
    def run(name=name):
      with updater_state(name):
        us.update_state().force()
        home._wake_pending, home._wake_start = False, None
        draw(home, 3, last_frame=lambda: snap(f"update/four home, {name}"))
        want = us.chip(us.update_state().view)
        got, box = home._update_chip.chip, home._update_chip.rect
        if got != want:
          raise AssertionError(f"chip {got}, the view says {want}")
        commit = home._version_commit_label
        commit_end = commit.rect.x + commit.text_width if commit.text else 0
        if box.x < commit_end or box.x + box.width > width or box.y < 0 or box.y + box.height > height - bp_home.ROW_H:
          raise AssertionError(f"chip {box}: commit ends at {commit_end}, screen {width}x{height}")

        sheet = us.UpdateSheetMici(panel)
        gui_app.push_widget(sheet)
        try:
          draw(sheet, 40, last_frame=lambda: snap(f"update/four sheet, {name}"))  # past the slide up
          row = [b for b, _ in sheet._targets]
          if row != list(sheet.buttons()):
            raise AssertionError(f"drawn {row}, buttons() {sheet.buttons()}")
          swipe_area = height * NavWidget.BACK_TOUCH_AREA_PERCENTAGE
          boxes = [r for _, r in sheet._targets]
          for b, r in sheet._targets:
            if r.x < 0 or r.x + r.width > width or r.y < swipe_area or r.y + r.height > height:
              raise AssertionError(f"{b.name} at {r}: off screen or where a swipe down starts ({swipe_area:.0f})")
          for a, b in itertools.pairwise(boxes):
            if a.x + a.width > b.x:
              raise AssertionError(f"buttons overlap: {a}, {b}")
        finally:
          gui_app.pop_widgets_to(layout, instant=True)
    attempt(f"update/four, {name}", run)
