"""BluePilot UI classes against the upstream classes they extend (no window: fonts and textures stubbed)."""
import ast
import importlib
import inspect
import tempfile
import textwrap
import unittest
from pathlib import Path
from unittest import mock

import raylib_nb as rl

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.bp.tests.test_bluepilot_imports import bluepilot_modules
from openpilot.system.ui.lib.application import gui_app


def is_bluepilot_class(cls) -> bool:
  return cls.__module__.startswith(("bluepilot.", "openpilot.bluepilot.")) or ".bp." in cls.__module__


def _tree(func_or_cls):
  try:
    return ast.parse(textwrap.dedent(inspect.getsource(func_or_cls)))
  except (OSError, TypeError):
    return ast.Module(body=[], type_ignores=[])


def self_attributes(func_or_cls) -> tuple[set[str], set[str]]:
  """(names read as self.<name>, names assigned as self.<name>) in the source; reads guarded by
  hasattr(self, "<name>") don't count."""
  read, assigned, guarded = set(), set(), set()
  for node in ast.walk(_tree(func_or_cls)):
    if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "self":
      (assigned if isinstance(node.ctx, ast.Store) else read).add(node.attr)
    elif (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "hasattr" and len(node.args) == 2
          and isinstance(node.args[0], ast.Name) and node.args[0].id == "self" and isinstance(node.args[1], ast.Constant)):
      guarded.add(node.args[1].value)
  return read - guarded, assigned


def super_attributes(func) -> set[str]:
  """Names used as super().<name> in the source."""
  return {node.attr for node in ast.walk(_tree(func))
          if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Call)
          and isinstance(node.value.func, ast.Name) and node.value.func.id == "super"}


def bad_upstream_calls(func, cls) -> dict[str, str]:
  """self.<name>(...) / super().<name>(...) calls in func that don't fit the upstream method's signature."""
  bad = {}
  for node in ast.walk(_tree(func)):
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
      continue
    receiver, name = node.func.value, node.func.attr
    if isinstance(receiver, ast.Name) and receiver.id == "self":
      target = inspect.getattr_static(cls, name, None)
    elif isinstance(receiver, ast.Call) and isinstance(receiver.func, ast.Name) and receiver.func.id == "super":
      target = next((vars(c)[name] for c in cls.__mro__[1:] if name in vars(c)), None)
    else:
      continue
    if (not inspect.isfunction(target) or target.__module__.startswith(("bluepilot.", "openpilot.bluepilot.")) or ".bp." in target.__module__
        or any(isinstance(a, ast.Starred) for a in node.args) or any(k.arg is None for k in node.keywords)):
      continue
    try:
      inspect.signature(target).bind(None, *node.args, **{k.arg: None for k in node.keywords if k.arg is not None})
    except TypeError as e:
      bad[ast.unparse(node)] = f"{target.__qualname__}: {e}"
  return bad


def upstream_bases(cls) -> list[type]:
  return [b for b in cls.__mro__[1:] if not is_bluepilot_class(b) and b.__module__ not in ("builtins", "abc", "enum", "typing")]


def unresolved_references(cls) -> dict[str, str]:
  """Names that don't resolve on a BluePilot class with an upstream base, usually because upstream renamed or
  moved them (often onto a sunnypilot subclass the BluePilot class doesn't extend):
  - self.<name> used by an upstream method that runs on cls (not overridden) or by cls's own methods, that nothing
    in cls's MRO defines or assigns;
  - super().<name> in cls's own methods that no class after cls in its MRO defines;
  - calls from cls's own methods to an upstream method that don't fit its signature."""
  assigned = set().union(*(self_attributes(c)[1] for c in cls.__mro__ if c is not object))
  after_cls = cls.__mro__[1:]
  missing = {}
  for owner in [cls, *upstream_bases(cls)]:
    for name, func in vars(owner).items():
      if not inspect.isfunction(func) or (owner is not cls and getattr(cls, name, None) is not func):
        continue  # overridden further down the MRO: never runs on cls
      for attr in self_attributes(func)[0]:
        if not hasattr(cls, attr) and attr not in assigned:
          missing[f"self.{attr}"] = f"{owner.__qualname__}.{name}"
      if owner is cls:
        missing.update(bad_upstream_calls(func, cls))
        for attr in super_attributes(func):
          if not any(attr in vars(c) for c in after_cls):
            missing[f"super().{attr}"] = f"{owner.__qualname__}.{name}"
  return missing


def sized_texture(_path, width=None, height=None, *args, **kwargs) -> rl.Texture:
  texture = rl.Texture()
  texture.width, texture.height = width or 0, height or 0
  return texture


class TestUIClasses(unittest.TestCase):
  def setUp(self):
    for patch in (mock.patch.object(gui_app, "font", return_value=rl.Font()),
                  mock.patch.object(gui_app, "texture", side_effect=sized_texture)):
      patch.start()
      self.addCleanup(patch.stop)

  def test_drive_place_names_require_confirmation_and_recheck_parking(self):
    from openpilot.selfdrive.ui.bp.widgets import companion_setup as page
    refresh = mock.Mock()
    with (tempfile.TemporaryDirectory() as folder, mock.patch.object(page.ui_state, "is_offroad", return_value=True) as parked,
          mock.patch.multiple(page.setup, STATE=Path(folder), DRIVE_PLACES=Path(folder) / "drive-places"),
          mock.patch.object(gui_app, "big_ui", return_value=True) as big,
          mock.patch.object(page, "confirm_action") as confirm, mock.patch.object(page, "SettingDescriptionDialog") as cards,
          mock.patch.object(gui_app, "push_widget"), mock.patch.object(gui_app, "pop_widget")):
      page.request_drive_places(True, refresh)
      self.assertFalse(page.setup.drive_places_enabled())
      self.assertRegex(confirm.call_args.args[0], "OpenStreetMap Nominatim")
      parked.return_value = False
      confirm.call_args.args[-1]()
      self.assertFalse(page.setup.drive_places_enabled())
      parked.return_value = True
      big.return_value = False
      page.request_drive_places(True, refresh)
      self.assertEqual(cards.call_args.args[1], confirm.call_args.args[0])
      self.assertFalse(page.setup.drive_places_enabled())
      action = cards.return_value._scroller.add_widget.call_args.args[0]
      action._click_callback()
      self.assertTrue(page.setup.drive_places_enabled())
      page.request_drive_places(False, refresh)
      self.assertFalse(page.setup.drive_places_enabled())
      self.assertEqual(cards.call_count, 1)

  def test_live_off_waits_for_confirmation_and_rechecks_parked(self):
    from openpilot.selfdrive.ui.bp.widgets import companion_setup as page
    refresh = mock.Mock()
    with (mock.patch.object(page.setup, "camera_preview_enabled", return_value=True) as cameras,
          mock.patch.object(page.ui_state, "is_offroad", return_value=True) as parked,
          mock.patch.object(page, "confirm_action") as dialog, mock.patch.object(page.setup, "set_live_preview") as save):
      page.request_live(False, refresh)
      save.assert_not_called()
      self.assertRegex(dialog.call_args.args[0], "clears camera access")
      self.assertEqual(" ".join(dialog.call_args.args[2].split()), "Slide to turn off live view and cameras")
      parked.return_value = False
      dialog.call_args.args[3]()
      save.assert_called_once_with(False, False)  # setup refuses the change
      parked.return_value = True
      cameras.return_value = False
      page.request_live(False, refresh)
      save.assert_called_with(False, True)
      dialog.assert_called_once()

  def test_live_view_permissions_on_both_devices(self):
    from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
    from openpilot.selfdrive.ui.bp.widgets import companion_setup
    with mock.patch("raylib_nb.get_time", return_value=0.0):
      description = CompanionPanel()._live.description
      toggle = companion_setup.CompanionSetup()._live
    self.assertEqual(toggle.get_value(), "Hold for details")
    with (mock.patch.object(companion_setup, "SettingDescriptionDialog") as details,
          mock.patch.object(gui_app, "push_widget") as push,
          mock.patch.object(companion_setup.setup, "set_live_preview") as change):
      assert toggle._long_press_callback
      toggle._long_press_callback()
      details.assert_called_once_with(toggle.text, description)
      push.assert_called_once_with(details.return_value)
      change.assert_not_called()
    for capability in ("driving data", "logs", "mirror", "settings", "bookmarks", "hotspot", "Cameras need separate"):
      self.assertTrue(capability in description, f"Missing live permission detail: {capability}")

  def test_app_download_codes_on_both_devices(self):
    from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
    from openpilot.selfdrive.ui.bp.widgets import companion_setup
    first_boot = companion_setup.first_boot
    with mock.patch("raylib_nb.get_time", return_value=0.0):
      panel, page = CompanionPanel(), companion_setup.CompanionSetup()
    # comma 3X: one code at a time on the side card, and a second press hides it
    for platform in ("ios", "android"):
      panel._show_app(platform)
      card = panel._qr_card()
      assert card is not None
      self.assertEqual(card[2]._url, first_boot.download_url(platform))
    panel._show_app("android")
    self.assertIsNone(panel._app_qr)
    # comma four: each row opens its own code
    for row, platform in zip(page._app_rows, ("ios", "android"), strict=True):
      with mock.patch.object(gui_app, "push_widget") as push:
        assert row._click_callback
        row._click_callback()
      self.assertEqual(push.call_args.args[0]._qr._url, first_boot.download_url(platform))

  def test_remote_settings_permission_on_both_devices(self):
    from openpilot.selfdrive.ui.bp.layouts.settings.companion_panel import CompanionPanel
    from openpilot.selfdrive.ui.bp.widgets import companion_setup
    with mock.patch("raylib_nb.get_time", return_value=0.0):
      panel, page = CompanionPanel(), companion_setup.CompanionSetup()
    self.assertEqual(panel._remote_settings.title, "Remote Settings Changes")
    # Keep the first line clear of the indicator in the top right of the comma four card.
    self.assertEqual(page._remote_settings.text, "Remote\nSettings Changes")
    for screen in (panel, page):
      with (self.subTest(screen=type(screen).__name__), mock.patch.object(screen, "_refresh"),
            mock.patch.object(companion_setup.status, "set_remote_settings") as save,
            mock.patch.object(companion_setup.ui_state, "is_offroad", return_value=False) as parked):
        screen._toggle_remote_settings(True)
        save.assert_not_called()
        parked.return_value = True
        screen._toggle_remote_settings(True)
        save.assert_called_once_with(companion_setup.ui_state.params, True)

  def test_comma_four_home_layout(self):
    from openpilot.selfdrive.ui.bp.mici.layouts.home import BpMiciHomeLayout
    home = BpMiciHomeLayout()
    self.assertEqual(home._openpilot_label.text, "bluepilot")
    with mock.patch("raylib_nb.get_time", return_value=0.0):
      home._set_chestnut_visibility()  # upstream's mici home _render calls this under the sunnypilot UI

  def test_comma_four_big_button_text_widths_match_bp7(self):
    from openpilot.selfdrive.ui.bp.mici.widgets.button_bp import BigButtonBP, BigMultiToggleBP
    # upstream's _draw_content asks for these two widths (it had one, _width_hint, in BP7)
    plain = BigButtonBP("Lateral", "value")
    self.assertEqual((plain._title_width_hint(), plain._subtitle_width_hint()), (402 - 2 * 40,) * 2)
    icon = rl.Texture()
    icon.width = 54
    with_icon = BigButtonBP("Lateral", "value", icon=icon)
    self.assertEqual((with_icon._title_width_hint(), with_icon._subtitle_width_hint()), (402 - 2 * 40 - 54 - 20,) * 2)
    multi = BigMultiToggleBP("Mode", ["A", "B"])
    self.assertEqual((multi._title_width_hint(), multi._subtitle_width_hint()), (402 - 2 * 40 - 84,) * 2)  # clear of the pills

  def test_upstream_methods_find_what_they_use(self):
    checked = 0
    for module_name in bluepilot_modules():
      module = importlib.import_module(module_name)
      for _, cls in inspect.getmembers(module, inspect.isclass):
        if cls.__module__ != module.__name__ or not is_bluepilot_class(cls) or not upstream_bases(cls):
          continue
        checked += 1
        with self.subTest(cls=f"{cls.__module__}.{cls.__qualname__}"):
          self.assertEqual(unresolved_references(cls), {})
    self.assertGreater(checked, 50)


class TestSettingIcons(unittest.TestCase):
  def test_every_setting_icon_file_exists(self):
    from openpilot.selfdrive.ui.bp.lib.setting_icons import PARAM_ICONS
    assets = Path(__file__).resolve().parents[3] / "assets"  # selfdrive/assets, where gui_app.texture resolves paths
    for param, path in PARAM_ICONS.items():
      with self.subTest(param=param):
        self.assertTrue((assets / path).resolve().is_file(), path)


class TestComma4SettingsPages(OpenpilotTestCase):
  """Open the comma four BluePilot settings and every page it pushes, and press every item on each
  (step controls through their -/+ handlers). Drawing isn't covered."""

  def test_every_page_opens_and_every_item_presses(self):
    from openpilot.bluepilot.system.bluetooth import setup as bluetooth_setup
    pushed: list = []
    # the Companion page's switches write their flags here instead of /data
    flags = Path(self.enterContext(tempfile.TemporaryDirectory()))
    patches = (mock.patch.object(gui_app, "font", return_value=rl.Font()),
               mock.patch.object(gui_app, "texture", side_effect=sized_texture),
               mock.patch.object(gui_app, "push_widget", side_effect=pushed.append),
               mock.patch.object(gui_app, "pop_widget"),
               mock.patch("raylib_nb.get_time", return_value=0.0),
               mock.patch("subprocess.run"), mock.patch("subprocess.Popen"), mock.patch("os.system"),
               mock.patch.multiple(bluetooth_setup, STATE=flags, ENABLED=flags / "enabled", LIVE_PREVIEW=flags / "live-preview",
                                   CAMERA_PREVIEW=flags / "camera-preview", DRIVE_PLACES=flags / "drive-places", ERROR=flags / "error"))
    for patch in patches:
      patch.start()
      self.addCleanup(patch.stop)
    from openpilot.selfdrive.ui.bp.mici.layouts.settings.bluepilot import BluePilotLayoutMici
    from openpilot.system.ui.lib.wifi_manager import Network, SecurityType

    from openpilot.selfdrive.ui.bp.lib.setting_icons import param_icon

    seen: set[int] = set()
    with_icons: list[str] = []

    def visit(widget, path):
      if id(widget) in seen:
        return
      seen.add(id(widget))
      path = f"{path}/{type(widget).__name__}"
      with self.subTest(page=path):
        widget.show_event()
        widget._update_state()
      for item in getattr(getattr(widget, "_scroller", None), "items", []):
        before = len(pushed)
        with self.subTest(item=f"{path}/{getattr(item, 'text', type(item).__name__)}"):
          item._update_state()
          # a setting stored in a param shows the comma 3X's icon for it (setting_icons.py)
          param = getattr(item, "param", None) or getattr(item, "_param", None)
          if isinstance(param, str) and hasattr(item, "_row_icon"):
            self.assertIsNotNone(param_icon(param), f"no icon for {param}")
            self.assertIsNotNone(item._row_icon, f"{param}'s row draws no icon")
            with_icons.append(param)
          for press in ([item.minus_clicked, item.plus_clicked] if hasattr(item, "minus_clicked")
                        else [lambda item=item: item._handle_mouse_release(rl.Vector2(0, 0))]):
            press()
        for page in pushed[before:]:
          visit(page, path)

    root = BluePilotLayoutMici(lambda: None)
    with mock.patch.object(root._wifi_manager, "is_connection_saved", return_value=True):
      root._on_network_updated([Network("home", 80, list(SecurityType)[0], False)])  # enables the preferred network page
    visit(root, "")
    self.assertGreater(len(pushed), 10)
    self.assertGreater(len(with_icons), 50)


if __name__ == "__main__":
  unittest.main()
