"""
BluePilot's own icons, in bluepilot/assets/offroad/: white on transparent, square, 512 px; each place scales them to
its own size when it loads them.

BP_ICON is the letters BP in Audiowide (the comma four home screen's face for "bluepilot"), for the entries that open
BluePilot's settings: the comma 3X settings sidebar and the comma four's settings button. Each settings row has a
glyph for what its control does (icon_<name>.png).
"""

# for gui_app.texture(), which resolves against openpilot/selfdrive/assets
ASSET_DIR = "../../../bluepilot/assets/offroad/"
BP_ICON = ASSET_DIR + "icon_bp.png"


def bp_icon(name: str) -> str:
  """icon_<name>.png, for gui_app.texture()."""
  return f"{ASSET_DIR}icon_{name}.png"


def list_icon(path: str) -> str:
  """A path for gui_app.texture() (from openpilot/selfdrive/assets), made one for a list_view item's icon= or
  set_icon(), which load from icons/ (list_view.ListItem.set_icon)."""
  return "../" + path


def bp_list_icon(name: str) -> str:
  """icon_<name>.png, for a list_view item's icon= or set_icon()."""
  return list_icon(bp_icon(name))
