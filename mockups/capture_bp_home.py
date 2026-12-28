"""Capture the comma four home, settings and dialogs with synthetic data on a desktop.

From the repo root after building openpilot, run `python -m mockups.capture_bp_home`.
Set STOCK_REGRESSION=1 for just the two upstream comparisons. The script prints
each PNG path. BP_CAPTURE_DIR overrides the temporary output directory.
"""
import os
import tempfile
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image
import raylib_nb as rl

from openpilot.cereal import messaging
from openpilot.common.hardware import PC
from openpilot.common.prefix import OpenpilotPrefix


def capture(widget, path: Path, frames: int = 30) -> None:
  """Save the current software framebuffer before end_drawing presents it."""
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app

  rect = rl.Rectangle(0, 0, gui_app.width, gui_app.height)
  for i in range(frames):
    ui_state.update()
    rl.begin_drawing()
    try:
      rl.clear_background(rl.BLACK)
      widget.render(rect)
      if i == frames - 1:
        # The CPU renderer stores rows bottom up. Drop the alpha channel.
        rgb = np.ascontiguousarray(rl.cpu.screen()[::-1, :, :3])
        Image.fromarray(rgb).save(path)
    finally:
      rl.end_drawing()
  print(f"[capture] wrote {path}")


def capture_pages(folder: Path, stock: bool) -> None:
  from openpilot.selfdrive.ui.mici.layouts.main import MiciMainLayout
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import MousePos, gui_app

  layout = MiciMainLayout()
  gui_app.pop_widgets_to(layout, instant=True)
  home, settings = layout._home_layout, layout._settings_layout

  def save(name: str, widget, frames: int = 30) -> None:
    capture(widget, folder / f"bp_home_{name}.png", frames)

  def network(online: bool) -> None:
    msg = messaging.new_message("deviceState")
    msg.deviceState.networkType = "wifi" if online else "none"
    msg.deviceState.networkStrength = "good" if online else "unknown"
    ui_state.sm.data["deviceState"] = msg.as_reader().deviceState

  network(True)
  # Wait out the staggered wake animation once, including the status icons.
  save("99-stock-home" if stock else "01-standard-ready", home, 150)
  if stock:
    gui_app.push_widget(settings)
    save("99-stock-settings", settings)
    return

  network(False)
  save("03-offline", home)
  network(True)
  gui_app.push_widget(layout._alerts_layout)
  save("04-alerts", layout._alerts_layout)
  gui_app.pop_widgets_to(layout, instant=True)
  gui_app.push_widget(settings)
  save("10-settings-landing", settings)

  # These tiles moved when Models and BluePilot were added. Follow named page
  # buttons only, never the circle buttons that change operating mode.
  buttons = {getattr(item, "text", ""): item for item in settings._scroller._items}
  for name in ("driving", "network", "device", "firehose", "developer", "bluepilot"):
    buttons[name]._handle_mouse_release(MousePos(0, 0))
    panel = gui_app.get_active_widget()
    if panel is None or panel is settings:
      raise RuntimeError(f"Failed to open the {name} page")
    save(name, panel)
    gui_app.pop_widgets_to(settings, instant=True)

  from openpilot.selfdrive.ui.bp.mici.widgets.big_input_dialog_bp import BigInputDialogBP
  from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog, BigConfirmationDialog

  for name, dialog in [
    ("20-dialog-info", BigDialog("Disengage first", "Disengage to power off.")),
    ("21-dialog-confirm", BigConfirmationDialog("slide to\npower off", gui_app.texture("icons_mici/settings/device/power.png", 64, 64),
                                                confirm_callback=lambda: None, exit_on_confirm=False, red=True)),
    ("22-dialog-input", BigInputDialogBP("enter APN...", "comma.ai", minimum_length=0)),
  ]:
    gui_app.push_widget(dialog)
    save(name, dialog)
    gui_app.pop_widgets_to(settings, instant=True)


def main() -> None:
  if not PC:
    raise SystemExit("Run this developer tool on a desktop.")
  os.environ.update(BIG="0", SCALE="1", OFFSCREEN="0")
  stock = os.getenv("STOCK_REGRESSION") == "1"
  folder = Path(os.getenv("BP_CAPTURE_DIR") or tempfile.mkdtemp(prefix="bp_home_"))
  folder.mkdir(parents=True, exist_ok=True)

  # Select the fork before importing the layouts. Keep all fixture parameters
  # and message sockets in a disposable prefix, isolated from a live process.
  with OpenpilotPrefix(), ExitStack() as stack:
    if stock:
      stack.enter_context(patch("openpilot.common.bluepilot.is_bluepilot", return_value=False))
    from openpilot.common.params import Params
    from openpilot.selfdrive.ui.tests.diff.replay import setup_state
    from openpilot.system.ui.lib.application import gui_app

    setup_state()
    # The replay fixture sets a fake ID. Without it, the notification, Prime
    # and firehose workers all use their local unregistered-device path.
    Params().remove("DongleId")
    rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
    gui_app.init_window("BP UI Capture", fps=60)
    try:
      with patch("openpilot.system.ui.lib.wifi_manager.WifiManager") as wifi:
        wifi.return_value.is_tethering_active.return_value = False
        wifi.return_value.ipv4_address = ""
        capture_pages(folder, stock)
    finally:
      gui_app.close()


if __name__ == "__main__":
  main()
