"""BluePilot: the BP sidebar's settings shortcuts, for ui_frames_child.py. A module of its own keeps the child under the
large-file limit. Imported by the child after raylib is set up.
"""


def draw_settings_shortcut(layout, draw, attempt, button: str, panel_name: str, case: str) -> None:
  """A BP sidebar shortcut (`button`, a SidebarBP attribute) opens its settings panel with the panel's row in view."""
  from openpilot.selfdrive.ui.layouts.main import MainState, PanelType
  from openpilot.system.ui.lib.application import MousePos

  def tap_shortcut():
    settings = layout._layouts[MainState.SETTINGS]
    panel = PanelType[panel_name]
    layout._set_mode_for_state()
    getattr(layout._sidebar, button)._handle_mouse_release(MousePos(0, 0))
    draw(layout, 1)

    assert layout._current_mode == MainState.SETTINGS and settings._current_panel == panel, f"shortcut did not open {panel_name}"
    nav = settings._sidebar_scroller
    row = settings._panels[panel].button_rect
    assert nav.rect.y <= row.y and row.y + row.height <= nav.rect.y + nav.rect.height, "selected row is clipped"

    nav.scroll_panel.set_offset(0)
    draw(layout, 1)
    assert nav.scroll_panel.offset == 0, "the menu jumped back after scrolling away"

  attempt(f"{case} reveals selected row", tap_shortcut)
