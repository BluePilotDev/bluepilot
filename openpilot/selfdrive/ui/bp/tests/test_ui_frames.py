"""BluePilot's UI drawn for real, offscreen, on both screens: the onroad view once per BluePilot display option
(synthetic messages, fake camera frames), then every settings page. A stale override only fails when its
code runs, so this draws frames instead of checking imports or signatures.

Each screen family runs in its own process (ui_frames_child.py): raylib has one window per process and the
3X layout (BIG) is chosen at import. On the Mac it draws into a hidden window. On Linux with no display CI sets
RAYLIB_BACKEND=headless (needs libegl1 and libgles2, as the unit test job installs).
Skips when no window can be created, except in CI.
"""
import concurrent.futures
import json
import os
import subprocess
import sys
import unittest

CHILD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ui_frames_child.py")
NO_WINDOW = 77
JETSON_STATS_STATES = 9  # the states ui_frames_child.jetson_stats_states() draws, on each device
UPDATER_STATES = 12
SOFTWARE_HISTORY = 3  # the 3X Software panel's Refresh, and its full history full and empty (draw_tici_software_history)
COMMA_UTILITY_STATES = 4
UTILITIES_KEY_STATES = 5  # the utilities page with the GitHub key in each state, on each device (draw_*_software_panel)
REPAIR_STATES = 5  # the 3X Repair & Utilities page's repairs in each state (draw_tici_repairs)
RESET_PHASES = 7 + 1  # the 3X Reset to Origin page in each phase, and a hold starting the reset
SUBMODULE_STATES = 3  # the 3X Submodules page: all current, one out of sync, a sync running
MICI_REPAIR_STATES = 7  # the comma four's repairs in each state (draw_mici_repairs)
MICI_RESET_PHASES = 7 + 1  # the comma four's reset page in each phase, and its slider starting the reset
MICI_SUBMODULE_STATES = 3  # the comma four's submodules page: all current, two out of sync, a sync running
# the comma four's Remote Support page in each state, its start slider and the QR page (draw_mici_remote_support)
MICI_REMOTE_SUPPORT_STATES = 8 + 2
# the Companion page's Bluetooth states, on each device (ui_frames_child.draw_companion_bluetooth): setup.status(), whether
# Bluetooth is on, and whether this AGNOS has the radio
COMPANION_BLUETOOTH_STATES = {
  "off": ("Off", False, True),
  "starting": ("Starting Bluetooth", True, True),
  "service paused": ("Waiting for Companion", True, True),
  "on": ("Bluetooth is on", True, True),
  "no AGNOS radio": ("Bluetooth needs sunnypilot AGNOS", False, False),
  "radio did not come up": ("Bluetooth radio did not come up", True, True),
  "companion did not start": ("Could not start Companion Bluetooth pairing", True, True),
  "car on, no phone": ("Off while the car is on. Pair a phone with the car off.", True, True),
  "car on, live view off": ("Bluetooth is on", True, True),
}
# the Companion page with this many phones paired, on each device (ui_frames_companion_pairing.draw_companion_phones)
COMPANION_PHONE_COUNTS = (0, 1, 2, 3)
# the prompt for a phone's Wi-Fi change, on each device (ui_frames_child.draw_companion_wifi_approval): case, change, network,
# whether the comma knows the phone's name
COMPANION_WIFI_PROMPTS = (
  ("connect", "connect", "Home network 5G", True),
  ("connect, longest name", "connect", "W" * 32, True),
  ("long phone", "connect", "W" * 31 + "A", True),
  ("forget, different suffix", "forget", "W" * 31 + "B", True),
  ("repeated spaces", "connect", "Test  network", False),
  ("forget", "forget", "Coffee shop", True),
  ("order", "order", "", True),
  ("unnamed phone", "connect", "Home network 5G", False),
)
STEERING_DATABASE_STATES = 12  # the comma 3X Steering Database card's states (ui_frames_child.steering_database_states())
DC_CHARGE_STATES = 5  # the DC charge screen's states, on each device (ui_frames_child.draw_dc_charge_screen)


def run_family(family: str) -> tuple[int, str]:
  proc = subprocess.run([sys.executable, CHILD, family], capture_output=True, text=True, timeout=600)
  return proc.returncode, proc.stdout + proc.stderr


class TestUiFrames(unittest.TestCase):
  results: dict = {}
  output: dict = {}
  no_window: dict = {}

  @classmethod
  def setUpClass(cls):
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
      runs = dict(zip(("tici", "mici"), pool.map(run_family, ("tici", "mici")), strict=True))
    for family, (code, out) in runs.items():
      cls.output[family] = out
      reason = next((ln for ln in out.splitlines() if ln.startswith("NOWINDOW ")), None)
      if code == NO_WINDOW and reason:  # this family's own tests skip; the other family still runs and can fail
        cls.no_window[family] = reason
      line = next((ln for ln in out.splitlines() if ln.startswith("RESULTS ")), None)
      cls.results[family] = json.loads(line[len("RESULTS "):]) if line else None

  def _results(self, family: str) -> dict:
    if family in self.no_window:
      if os.environ.get("CI"):  # CI always has a window (RAYLIB_BACKEND=headless): no window there is a failure
        self.fail(f"{family}: no window in CI: {self.no_window[family]}")
      self.skipTest(f"{family}: {self.no_window[family]}")
    results = self.results[family]
    self.assertIsNotNone(results, f"{family} child crashed:\n{self.output[family][-6000:]}")
    return results

  def _check(self, family: str, prefix: str, expected: int):
    results = self._results(family)
    cases = {name: r for name, r in results.items() if name.startswith(prefix)}
    # an exact count, so a screen family that stops being drawn fails here
    self.assertEqual(len(cases), expected, f"{family} {prefix}: the case count changed. If a screen was added or removed "
                     + f"on purpose, update the number in this test; otherwise a case went missing. Drawn: {sorted(cases)}")
    for name, r in cases.items():
      with self.subTest(family=family, case=name):
        self.assertIsNone(r["error"], f"{family} {name}:\n{r['error']}")

  # theme pack cases: one per folder in openpilot/selfdrive/assets/bp_themes (11), plus any user packs in /data/bp_themes
  def test_tici_onroad(self):
    # onroad_cases: 42 3X-only + 10 Move Over for Trucks + 30 shared (including radar tracks on and off) + 11 theme packs; vision overlay
    # motion, main layout, controls debug panel; the eGPU icon style's 10 cases beside the badge's (#697); and BP view's
    # screen, with and without its settings; JetLink connecting, as the icon and as the badge
    self._check("tici", "onroad/", 42 + 10 + 30 + 11 + 3 + 10 + 2 + 2)

  def test_tici_settings(self):
    # One per settings panel, radar overlay size, Lanefull locked, Big Model states, the Jetson stats states, the Software
    # panel states and history, the Steering Database card's states and with the setting off, the Big Model log view
    # with and without lines, and the sidebar's Companion and BluePilot shortcuts.
    self._check("tici", "settings/", 20 + 1 + 1 + 18 + JETSON_STATS_STATES + UPDATER_STATES + SOFTWARE_HISTORY +
                COMMA_UTILITY_STATES + UTILITIES_KEY_STATES + REPAIR_STATES + RESET_PHASES + SUBMODULE_STATES +
                STEERING_DATABASE_STATES + 1 + 2 + 2)

  def test_tici_big_model_panel_drawn_in_each_state(self):
    self._check("tici", "settings/big model, ", 18)

  def test_tici_big_model_log_drawn_with_and_without_lines(self):
    self._check("tici", "settings/big model log, ", 2)

  def test_mici_onroad(self):
    # onroad_cases: 29 comma four-only (8 of them the Dashboard theme) + 30 shared (including radar tracks on and off)
    # + 11 theme packs; main layout; and the eGPU icon style's 10 cases beside the
    # badge's, and 6 more on the Dashboard theme (#697); and BP view's screen, with and without its settings;
    # Lower Right Only When Engaged: engaged, disengaged, and the option off;
    # the Set Speed choice of the Lower Right Display; JetLink connecting, as the icon and as the badge
    self._check("mici", "onroad/", 29 + 30 + 11 + 1 + 10 + 6 + 2 + 3 + 1 + 2)

  def test_mici_settings(self):
    # the Lateral page's three sunnypilot lane change rows add a press each; the Ford lateral adds four: presses on
    # Steering Support and Database Tuning, and the restart notice on the Lateral and Vehicle pages
    # the vehicle picker on the Vehicle page adds 7: presses on select and clear vehicle, the make and model pages, the
    # first make and first model pressed (the rest of each list is skipped), and the model's confirmation slider
    # Show Blendful Readout is gone from Visuals (sunnypilot removed the box it hid): one press fewer
    # the Regen Coasting toggle on the Longitudinal page adds a press
    # Report Firmware Status on the Vehicle page adds 2: its press and its confirmation slider
    # the BlueCruise Emulation page adds 5: its press, the page and presses on its five rows, less the two cluster rows
    # that moved there from the Vehicle page
    # the Companion entry adds 7 (its press, the page and presses on its five rows) and replaces the BP Portal's 3 (the
    # web routes server toggle, the QR code button and its dialog): 4 more
    # the Companion page's connection and remote access rows add 5: presses on Connected now, Remote access, Sign in
    # (hidden until there is a link), Remote Settings Changes and Sign out (nothing to sign out of: no confirmation)
    # the Software panel adds its utilities page in each key state and install now's key backup before AGNOS, and its
    # repairs, reset page and submodules page in each state
    # the Remote Support entry adds 7 (its press, the page, presses on its four buttons and the start slider), and its
    # page in each state
    # the DC Charge Screen toggle and Match Dash Brightness on the Vehicle page add their presses: 2
    # the Show Hand While You Steer toggle on Visuals adds a press, External GPU Badge Style another (#697), and Show
    # Steering at Limit on Lateral another (#680)
    # the Companion page's BP view toggles add their presses: Screen off, Hide status, Warnings only and Metered Wi-Fi
    # in BP view
    # Drive place names adds its switch, the disclosure page and presses on the title, text and Allow lookups.
    # Ford Radar Leads and Show Radar Tracks each add a press.
    # Lower Right Only When Engaged on Visuals adds a press.
    # sunnypilot's Bluetooth button adds 2: its press and its page
    # the Companion page's two app download rows add their presses and the download code's page: 3
    self._check("mici", "settings/", 2 + 2 + 104 + 1 + 1 + 3 + 4 + JETSON_STATS_STATES + 1 + 7 + 2 + 5 + 4 + UPDATER_STATES +
                COMMA_UTILITY_STATES + UTILITIES_KEY_STATES + 1 + MICI_REPAIR_STATES + MICI_RESET_PHASES +
                MICI_SUBMODULE_STATES + 7 + MICI_REMOTE_SUPPORT_STATES + 2 + 5 + 1 + 4 + 5 + 1 + 3)

  def test_dc_charge_screen_drawn_in_each_state(self):
    for family in ("tici", "mici"):
      self._check(family, "charge/", DC_CHARGE_STATES)

  def test_fan_slider_drawn_at_auto_and_a_least_speed(self):
    from openpilot.selfdrive.ui.bp.tests.ui_frames_fan import FAN_CASES
    for family, cases in FAN_CASES.items():
      self._check(family, "fan/", cases)

  def test_update_chip_and_sheet_drawn_in_each_updater_state(self):
    self._check("mici", "update/", UPDATER_STATES)  # the comma four's home chip and sheet (ui_frames_update_sheet.py)

  def test_comma_utility_drawn_in_each_download_state(self):
    for family in ("tici", "mici"):
      self._check(family, "settings/software comma utility, ", COMMA_UTILITY_STATES)

  def test_software_panels_and_home_card(self):
    self._check("tici", "settings/software panel, ", UPDATER_STATES)
    self._check("tici", "settings/software history, ", SOFTWARE_HISTORY)
    self._check("tici", "settings/software utilities, ", UTILITIES_KEY_STATES)
    self._check("tici", "settings/software repair, ", REPAIR_STATES)
    self._check("tici", "settings/software reset, ", RESET_PHASES)
    self._check("tici", "settings/software submodules, ", SUBMODULE_STATES)
    self._check("mici", "settings/software mici, ", 1 + UPDATER_STATES + 1)
    self._check("mici", "settings/software utilities mici, ", UTILITIES_KEY_STATES)
    self._check("mici", "settings/software repair mici, ", MICI_REPAIR_STATES)
    self._check("mici", "settings/software reset mici, ", MICI_RESET_PHASES)
    self._check("mici", "settings/software submodules mici, ", MICI_SUBMODULE_STATES)
    self._check("mici", "settings/remote support mici, ", MICI_REMOTE_SUPPORT_STATES)
    self._check("tici", "home/software", 8 + UPDATER_STATES)
    self._check("tici", "home/cards", 2 + 1)  # paired, unpaired, and a tap on the Software card opening the panel

  def test_companion_bluetooth_drawn_in_each_state(self):
    for family in ("tici", "mici"):
      self._check(family, "companion/bluetooth, ", len(COMPANION_BLUETOOTH_STATES))

  def test_companion_first_boot_on_both_displays(self):
    for family in ("tici", "mici"):
      self._check(family, "companion/first boot", 1)

  def test_companion_pairing_shows_name_then_code_and_lockout(self):
    for family in ("tici", "mici"):
      self._check(family, "companion/pairing, ", 3)

  def test_companion_lists_each_paired_phone(self):
    for family in ("tici", "mici"):
      self._check(family, "companion/phones, ", len(COMPANION_PHONE_COUNTS))

  def test_mici_pairing_code_is_visible(self):
    self._check("mici", "companion/qr, ", 1)

  def test_companion_wifi_prompt_drawn_for_each_change(self):
    for family in ("tici", "mici"):
      self._check(family, "companion/wifi, ", len(COMPANION_WIFI_PROMPTS))

  def test_jetson_stats_drawn_in_each_state(self):
    for family in ("tici", "mici"):
      with self.subTest(family=family):
        self._check(family, "settings/jetson stats, ", JETSON_STATS_STATES)

  def test_mici_home_pages(self):
    # the page order, the Driving Models page in each state, the page gone while in view, its tap
    self._check("mici", "home/", 1 + 6 + 1 + 1)

  def test_tici_driving_models_card(self):
    self._check("tici", "home/driving models", 2 * 6)

  def test_tici_drive_stats_card(self):
    self._check("tici", "home/drive stats", 2)

  def test_tici_update_view(self):
    # a release (each of its three tabs), a dev build (BluePilot and SP tabs), a build it can't read, while it reads,
    # opening from home, the install guard, fullscreen expansion, and installed release changes
    self._check("tici", "home/update view", 3 + 2 + 1 + 1 + 1 + 1 + 1 + 1)

  def test_tici_bluepilot_settings_page_drawn_with_sections_open(self):
    calls = self._results("tici")["settings/BLUEPILOT"]["calls"]
    for drawn in ("sections expanded", "CollapsibleSectionHeader._render", "FloatControlAction._render", "settings icons loaded"):
      with self.subTest(drawn=drawn):
        self.assertGreater(calls.get(drawn, 0), 0)

  def test_lanefull_locked_drawn(self):
    # #285: the lateral settings drawn with Blendful running, in both lateral modes
    for family in ("tici", "mici"):
      with self.subTest(family=family):
        result = self._results(family)["settings/lanefull locked"]
        self.assertIsNone(result["error"], result["error"])
        self.assertEqual(result["calls"].get("lanefull locked pages drawn"), 2)

  def test_mici_jetlink_link_list_drawn(self):
    # #314: the JetLink link button opens its Off / USB / iOS list
    results = self._results("mici")
    drawn = [name for name in results if name.endswith("/JetlinkLayoutMici/JetlinkLinkSelect")]
    self.assertEqual(len(drawn), 1, "the link list was never opened")
    self.assertIsNone(results[drawn[0]]["error"], results[drawn[0]]["error"])

  def test_tici_steering_database_drawn_in_each_state(self):
    # each state drawn whole on the 3X's screen at the bottom of the BluePilot panel, and gone with the setting off
    self._check("tici", "settings/steering database, ", STEERING_DATABASE_STATES + 1)

  def test_tici_controls_debug_panel_drawn(self):
    self.assertGreater(self._results("tici")["onroad/controls debug panel"]["calls"].get("DebugDataCard._render", 0), 0)

  def test_mici_model_source_icon_drawn(self):
    calls = self._results("mici")["onroad/model source icon"]["calls"]
    self.assertGreater(calls.get("model source icon drawn", 0), 0)

  def test_lane_center_line_drawn(self):
    # sunnypilot's lane-center (blendful) line, engaged with lateral active: the 3X override used to skip it
    for family in ("tici", "mici"):
      with self.subTest(family=family):
        self.assertGreater(self._results(family)["onroad/defaults"]["calls"].get("lane-center line polygon", 0), 0)


if __name__ == "__main__":
  unittest.main()
