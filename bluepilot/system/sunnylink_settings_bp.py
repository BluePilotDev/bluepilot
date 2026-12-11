"""BluePilot: what sunnylink's settings show that only the device knows, filled in each time sunnylink asks.

settings_ui.json is built ahead of time, so generate_settings_schema calls inject() on every request for:
  - BPThemePack (Theme): the themes this device has (theme_pack.selector_entries: the bundled packs, the ones
    copied to /data/bp_themes, and Dashboard on a comma four), as the device's own selector lists them.
  - FordPrefFirmwareLateral (Database Tuning): the Steering Support row the device's lateral settings show
    (ford_lateral_support.support_row), ahead of the setting's own description.
A failure leaves that item as settings_ui.json has it.
"""
from collections.abc import Callable

from openpilot.common.swaglog import cloudlog


def _theme_options() -> list[dict]:
  from openpilot.selfdrive.ui.bp.lib import theme_pack
  from openpilot.common.hardware import HARDWARE
  # Dashboard is drawn only by the comma four (mici) so far
  entries = theme_pack.selector_entries(include_dashboard=HARDWARE.get_device_type() == "mici")
  return [{"value": value, "label": label} for label, value in entries]


def _steering_support_first(item: dict) -> None:
  from openpilot.common.params import Params
  from openpilot.bluepilot.selfdrive.car.ford_lateral_support import SUPPORT_PARAM, support_row
  value, text = support_row(Params().get(SUPPORT_PARAM))
  item["description"] = f"Steering Support: {value}. {text} {item['description']}"


def inject(walk: Callable[[dict, Callable[[dict], None]], None], schema: dict) -> None:
  """Fill the items above in schema. walk: generate_settings_schema's _walk_all_items."""

  def set_options(item: dict) -> None:
    item["options"] = _theme_options()

  fill = {
    "BPThemePack": set_options,
    "FordPrefFirmwareLateral": _steering_support_first,
  }

  def visitor(item: dict) -> None:
    apply = fill.get(item.get("key"))
    if apply is None:
      return
    try:
      apply(item)
    except Exception:
      cloudlog.exception(f"BluePilot: sunnylink settings, couldn't fill {item.get('key')}")

  walk(schema, visitor)
