#!/usr/bin/env python3
"""Write Companion's demo settings catalog (bluepilot/mobile/src/demo-settings.json) from the real generated catalog.

The demo is a parked Ford on a comma 3X with every param at its default, except DEMO_VALUES, so it shows each
category, a sub-panel that is off and settings waiting on another one. Each item's rules that read other settings go
into "dependencies", so the demo grays and enables items as the real comma would. Run it after the catalog changes:

  python -m bluepilot.tools.companion_demo_settings
"""
import json
from pathlib import Path

from bluepilot.backend import companion_settings as cs
from openpilot.common.params import Params

OUTPUT = Path(__file__).resolve().parents[1] / "mobile" / "src" / "demo-settings.json"
DEMO_VALUES = {"IsOffroad": True, "Mads": True, "IsMetric": False, "BPShowConfidenceBall": True}
CAPABILITIES = {
  "protocol_version": 1, "has_longitudinal_control": True, "has_icbm": False, "icbm_available": False,
  "torque_allowed": False, "brand": "ford", "platform": "FORD_F_150_MK14", "pcm_cruise": False,
  "alpha_long_available": False, "steer_control_type": "angle", "has_bsm": True, "is_release": False,
  "is_sp_release": False, "is_development": True, "tesla_has_vehicle_bus": False, "has_stop_and_go": True,
  "stock_longitudinal": False, "device_type": "tizi", "subaru_has_sng": False, "hyundai_alpha_long_available": False,
  "toyota_tss2": False, "custom_model_active": False, "bp_battery": True, "bp_power_flow": True,
  "bp_cluster": True, "bp_blinker_hold": True,
}


class DefaultParams:
  """Params with each key at its params_keys.h default, and DEMO_VALUES."""

  def __init__(self):
    self.metadata = Params()

  def get_type(self, key):
    return self.metadata.get_type(key)

  def get(self, key, block=False, return_default=False):
    if key in DEMO_VALUES:
      return DEMO_VALUES[key]
    return self.metadata.get_default_value(key) if return_default else None

  def get_bool(self, key, block=False):
    return bool(DEMO_VALUES.get(key, False))


def _demo_rule(rule, handles):
  """A rule the demo can evaluate against its own values, or None for one it can't."""
  kind = rule.get("type")
  if kind == "param" and rule["key"] in handles:
    return {"key": rule["key"], "equals": rule["equals"]}
  if kind == "param_compare" and rule["key"] in handles:
    return {"key": rule["key"], "op": rule["op"], "value": rule["value"]}
  if kind == "not" and (inner := _demo_rule(rule["condition"], handles)) is not None:
    return {"not": inner}
  if kind in ("any", "all"):
    children = [_demo_rule(child, handles) for child in rule["conditions"]]
    if all(child is not None for child in children):
      return {kind: children}
  return None


def generate():
  params = DefaultParams()
  catalog = cs.build(params, cs.THREE_X, caps=dict(CAPABILITIES))
  keys = {item.key for item in catalog.items.values()}
  dependencies = {}
  for item in catalog.items.values():
    rules = []
    for rule in item.rules:
      if not cs.is_dependency(rule):
        continue
      demo = _demo_rule(rule, keys)
      if demo is not None:
        rules.append({"rule": demo, "reason": cs.failure_reason(rule, catalog.ctx)})
    if rules:
      dependencies[item.key] = rules
  index = catalog.index()
  panels = [{**entry, "sections": catalog.panel(number)["sections"]} for number, entry in enumerate(index["panels"])]
  return {**index, "panels": panels, "dependencies": dependencies}


def dump(document):
  """JSON with one setting per line, so a change to the catalog reads as a short diff."""
  lines = ["{"]
  head = {key: value for key, value in document.items() if key not in ("panels", "dependencies")}
  for key, value in head.items():
    lines.append(f"  {json.dumps(key)}: {json.dumps(value)},")
  lines.append('  "panels": [')
  for number, panel in enumerate(document["panels"]):
    meta = {key: value for key, value in panel.items() if key != "sections"}
    lines.append("    " + json.dumps(meta)[:-1] + ', "sections": [')
    for index, section in enumerate(panel["sections"]):
      section_meta = {key: value for key, value in section.items() if key not in ("items", "subPanels")}
      lines.append("      " + json.dumps(section_meta)[:-1] + ', "items": [')
      lines.append(",\n".join("        " + json.dumps(item) for item in section["items"]))
      subs = section.get("subPanels", [])
      if subs:
        lines.append('      ], "subPanels": [')
        for sub_index, sub in enumerate(subs):
          sub_meta = {key: value for key, value in sub.items() if key != "items"}
          lines.append("        " + json.dumps(sub_meta)[:-1] + ', "items": [')
          lines.append(",\n".join("          " + json.dumps(item) for item in sub["items"]))
          lines.append("        ]}" + ("," if sub_index < len(subs) - 1 else ""))
      lines.append("      ]}" + ("," if index < len(panel["sections"]) - 1 else ""))
    lines.append("    ]}" + ("," if number < len(document["panels"]) - 1 else ""))
  lines.append("  ],")
  lines.append('  "dependencies": {')
  entries = list(document["dependencies"].items())
  lines.append(",\n".join(f"    {json.dumps(key)}: {json.dumps(value)}" for key, value in entries))
  lines.append("  }")
  lines.append("}")
  text = "\n".join(line for line in lines if line) + "\n"
  assert json.loads(text) == document
  return text


if __name__ == "__main__":
  OUTPUT.write_text(dump(generate()))
  print(f"wrote {OUTPUT}")
