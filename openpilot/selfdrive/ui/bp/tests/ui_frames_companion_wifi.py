"""BluePilot: the prompt a phone's Wi-Fi change puts on the comma's screen, for ui_frames_child.py. A module of its own keeps
the child under the large-file limit. Imported by the child after raylib is set up.
"""
from openpilot.selfdrive.ui.bp.tests.test_ui_frames import COMPANION_WIFI_PROMPTS


def draw_companion_wifi_approval(family, layout, draw, attempt, snap=lambda name: None) -> None:
  """The prompt a phone's Wi-Fi change puts on the comma's screen (companion_wifi.py), for each kind of change, from a
  named phone and from one the comma cannot name; Allow and Decline answer the request they were drawn for."""
  from unittest import mock
  import raylib_nb as rl
  from openpilot.bluepilot.system.bluetooth import wifi
  from openpilot.selfdrive.ui.bp.widgets import companion_wifi
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.application import FontWeight, gui_app
  from openpilot.system.ui.lib.text_measure import measure_text_cached

  def check_prompt(dialog, case, ssid, phone_name):
    # Check the final draw calls. The source string can contain a complete name even when the label elides it.
    lines = []
    draw_text = rl.draw_text_ex

    def record(font, text, pos, size, spacing, color):
      extent = measure_text_cached(font, text, size, spacing)
      if pos.x >= 0 and pos.x + extent.x <= gui_app.width + 1:
        lines.append((text, pos.y, pos.y + extent.y, font.texture.id))
      draw_text(font, text, pos, size, spacing, color)

    with mock.patch.object(rl, "draw_text_ex", record):
      draw(dialog, 1, last_frame=lambda: snap(f"companion wifi {case}"))
    visible = "".join(line[0] for line in lines)
    if ssid not in visible or phone_name not in visible:
      raise AssertionError(f"Missing network or phone name in {visible!r}")
    if family == "tici":
      if not all(button in visible for button in ("Allow", "Decline")):
        raise AssertionError(f"Missing approval buttons in {visible!r}")
      title_bottom = max(bottom for _, _, bottom, font in lines if font == gui_app.font(FontWeight.BOLD).texture.id
                         and bottom < gui_app.height * 0.55)
      detail_top = min(top for _, top, _, font in lines if font == gui_app.font(FontWeight.NORMAL).texture.id)
      if title_bottom >= detail_top:
        raise AssertionError(f"Wi-Fi question ends at {title_bottom}, explanation starts at {detail_top}")

  for case, action, ssid, named in COMPANION_WIFI_PROMPTS:
    def run(case=case, action=action, ssid=ssid, named=named):
      phone = wifi.bond.Phone("a" * 16, "M" * wifi.bond.MAX_PHONE_NAME if case == "long phone" else "Sam's iPhone", 1.0)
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
          gui_app.push_widget(dialog)
          try:
            draw(dialog, 2)
            check_prompt(dialog, case, ssid, phone.name if named else "")
            click = dialog.buttons[1 if decision == "allow" else 0]._click_callback
            assert click is not None
            click()
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
        else:
          dialog = companion_wifi._mici_approval(request)
          gui_app.push_widget(dialog)
          try:
            draw(dialog, 20)  # past the push animation
            check_prompt(dialog, case, ssid, phone.name if named else "")
            dialog._choose(decision)
          finally:
            gui_app.pop_widgets_to(layout, instant=True)
        answered.assert_called_once_with("k" * 32, decision)
    attempt(f"companion/wifi, {case}", run)
