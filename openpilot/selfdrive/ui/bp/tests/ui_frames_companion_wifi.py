"""BluePilot: the prompt a phone's Wi-Fi change puts on the comma's screen, for ui_frames_child.py. A module of its own keeps
the child under the large-file limit. Imported by the child after raylib is set up.
"""
from openpilot.selfdrive.ui.bp.tests.test_ui_frames import COMPANION_WIFI_PROMPTS


def draw_companion_wifi_approval(family, layout, draw, attempt, snap=lambda name: None) -> None:
  """The prompt a phone's Wi-Fi change puts on the comma's screen (companion_wifi.py), for each kind of change, from a
  named phone and from one the comma cannot name; Allow and Decline answer the request they were drawn for."""
  from unittest import mock
  from openpilot.bluepilot.system.bluetooth import wifi
  from openpilot.selfdrive.ui.bp.widgets import companion_wifi
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import gui_app

  phone = wifi.bond.Phone("a" * 16, "Sam's iPhone", 1.0)
  for case, action, ssid, named in COMPANION_WIFI_PROMPTS:
    def run(case=case, action=action, ssid=ssid, named=named):
      request = {"key": "k" * 32, "action": action, "ssid": ssid, "count": 3 if action == "order" else 0,
                 "phone": phone.id if named else "f" * 16}
      decision = "deny" if action == "forget" else "allow"
      with (mock.patch.object(wifi.bond, "listing", return_value=[phone]), mock.patch.object(ui_state, "is_offroad", return_value=True),
            mock.patch.object(wifi, "answer", return_value=True) as answered):
        title = companion_wifi.question(request)
        if (phone.name in title) != named or (ssid and ssid not in title):
          raise AssertionError(f"prompt titled {title!r}")
        if family == "tici":
          dialog = companion_wifi.WifiApproval(request)
          draw(dialog, 3, last_frame=lambda: snap(f"companion wifi {case}"))
          click = dialog.buttons[1 if decision == "allow" else 0]._click_callback
          assert click is not None
          click()
        else:
          dialog = companion_wifi._mici_approval(request)
          gui_app.push_widget(dialog)
          try:
            draw(dialog, 20, last_frame=lambda: snap(f"companion wifi {case}"))  # past the push animation
            dialog._choose(decision)
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
        answered.assert_called_once_with("k" * 32, decision)
    attempt(f"companion/wifi, {case}", run)
