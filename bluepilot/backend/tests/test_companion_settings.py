import hashlib
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from bluepilot.backend import companion_params, companion_settings as cs
from bluepilot.backend.tests.settings_params import FORD_CAPABILITIES, SettingsParams
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _walk_all_items, generate_schema


def items_of(catalog, panel_id):
  number = next(index for index, panel in enumerate(catalog.panels) if panel["id"] == panel_id)
  document = catalog.panel(number)
  return document, {item["key"]: item for section in document["sections"]
                    for item in [*section["items"], *(entry for sub in section.get("subPanels", []) for entry in sub["items"])]}


class TestCompanionSettingsCatalog(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.schema = generate_schema()

  def build(self, values=None, model=cs.THREE_X, **caps):
    params = SettingsParams(values)
    capabilities = {**FORD_CAPABILITIES, "device_type": cs.DEVICE_TYPES[model], **caps}
    return params, cs.build(params, model, source=self.schema, caps=capabilities)

  def test_radar_track_display_is_optional_and_independent_of_ford_acc(self):
    for model in (cs.THREE_X, cs.FOUR):
      _, catalog = self.build({"FordPrefShowRadarLeadOverlay": False}, model=model)
      matches = [item for item in catalog.items.values() if item.key == "BPShowRadarTracks"]
      self.assertEqual(len(matches), 1)
      item = items_of(catalog, cs.VEHICLE_PANEL)[1]["BPShowRadarTracks"]
      self.assertFalse(item["default"])
      self.assertFalse(item["disabledReason"])
      self.assertFalse(item.get("driving"))

  def test_ford_radar_source_requires_can_fd_and_a_restart(self):
    for supported in (False, True):
      _, catalog = self.build(bp_canfd_radar=supported)
      item = items_of(catalog, cs.VEHICLE_PANEL)[1]["FordPrefCanFdRadarLeads"]
      self.assertEqual(bool(item["disabledReason"]), not supported)
      self.assertTrue(item["driving"] and item["restart"])
      self.assertFalse(item.get("onroad"))
      self.assertFalse(item["default"])

  def test_phone_settings_have_help_on_both_devices(self):
    for model in (cs.THREE_X, cs.FOUR):
      with self.subTest(model=model):
        _, catalog = self.build(model=model)
        missing = []
        for panel in catalog.panels:
          _, items = items_of(catalog, panel["id"])
          missing.extend(key for key, item in items.items() if not (item.get("description") or item.get("details")))
        self.assertEqual(missing, [])
        _, display = items_of(catalog, "display")
        self.assertRegex(display["OnroadScreenOffTimer"]["description"], "brightness")
        self.assertRegex(display["BPViewHideStatus"]["description"], "monitoring stays on")
        self.assertRegex(display["BPViewHideStatus"]["details"], "alerts still appear")

  def test_brand_specific_controls_have_explanations(self):
    for brand in self.schema["vehicle_settings"]:
      with self.subTest(brand=brand):
        _, catalog = self.build(brand=brand, torque_allowed=True, has_icbm=True, icbm_available=True)
        for panel in catalog.panels:
          _, items = items_of(catalog, panel["id"])
          self.assertEqual([k for k, v in items.items() if not (v.get("description") or v.get("details"))], [])

  def test_categories_are_every_schema_panel_the_brand_and_more(self):
    _, catalog = self.build()
    panels = sorted(self.schema["panels"], key=lambda panel: panel["order"])
    index = catalog.index()
    self.assertEqual(index["revision"], 2)
    ids = [panel["id"] for panel in index["panels"]]
    self.assertEqual([panel_id for panel_id in ids if panel_id not in (cs.VEHICLE_PANEL, cs.MORE_PANEL)], [panel["id"] for panel in panels])
    self.assertIn("models", ids)  # sunnylink keeps it on the comma; Companion edits it too
    self.assertEqual(ids.index(cs.VEHICLE_PANEL), ids.index("developer") - 1)  # order 8: after software (7), before developer (9)
    self.assertEqual(ids[-1], cs.MORE_PANEL)
    for entry in index["panels"]:
      source = next((panel for panel in panels if panel["id"] == entry["id"]), None)
      if source:
        self.assertEqual((entry["label"], entry["icon"], entry["description"]), (source["label"], source["icon"], source["description"]))
      self.assertEqual(entry["count"], sum(1 for item in catalog.items.values() if item.panel == entry["id"]))
    vehicle = index["panels"][ids.index(cs.VEHICLE_PANEL)]
    self.assertEqual(vehicle["label"], self.schema["vehicle_settings"]["ford"]["title"])

  def test_sections_sub_panels_and_sub_items_keep_the_schema_shape(self):
    _, catalog = self.build({"Mads": False})
    document, items = items_of(catalog, "steering")
    self.assertEqual([section["id"] for section in document["sections"]], ["mads", "blinker", "torque", "lane_change"])
    mads = document["sections"][0]
    sub = mads["subPanels"][0]
    self.assertEqual((sub["id"], sub["label"]), ("mads_settings", "MADS Settings"))
    self.assertEqual(sub["trigger"], {"handle": cs.handle_for("Mads"), "equals": True})
    self.assertEqual(sub["reason"], "Turn on Enable Modular Assistive Driving System (MADS) first.")
    self.assertEqual(items["MadsMainCruiseAllowed"]["disabledReason"], sub["reason"])
    self.assertTrue(items["MadsMainCruiseAllowed"]["restorable"])
    self.assertEqual(items["BlinkerMinLateralControlSpeed"]["parent"], cs.handle_for("BlinkerPauseLateralControl"))
    self.assertTrue(items["Mads"]["driving"])

  def test_controls_come_from_widgets_and_param_types(self):
    _, catalog = self.build({"IsMetric": False, "TorqueParamsOverrideEnabled": True})
    _, steering = items_of(catalog, "steering")
    _, cruise = items_of(catalog, "cruise")
    _, visuals = items_of(catalog, "visuals")
    self.assertEqual(steering["Mads"]["kind"], "toggle")
    self.assertEqual(steering["MadsSteeringMode"]["kind"], "buttons")
    self.assertEqual(steering["AutoLaneChangeTimer"]["kind"], "choice")
    self.assertEqual([option["value"] for option in steering["AutoLaneChangeTimer"]["options"]][:2], [-1, 0])
    friction = steering["TorqueParamsOverrideFriction"]
    self.assertEqual((friction["kind"], friction["min"], friction["max"], friction["step"]), ("number", 0.0, 1.0, 0.01))
    self.assertEqual(friction["label"], "Friction (Real-Time & Offline)")  # title_param_suffix
    self.assertEqual(cruise["SpeedLimitValueOffset"]["unit"], "mph")
    self.assertEqual(steering["BlinkerPauseLateralControl"]["kind"], "toggle")  # an int param shown as a toggle
    self.assertIsInstance(steering["BlinkerPauseLateralControl"]["value"], bool)
    tune = steering["TorqueControlTune"]["options"]
    self.assertEqual([option["value"] for option in tune], ["", 1.0, 0.0])
    self.assertEqual(len({option["wire"] for option in tune}), 3)
    self.assertEqual(visuals["ChevronInfo"]["kind"], "choice")
    _, metric = self.build({"IsMetric": True})
    self.assertEqual(items_of(metric, "cruise")[1]["SpeedLimitValueOffset"]["unit"], "km/h")

  def test_every_editable_schema_item_is_listed_once(self):
    _, catalog = self.build()
    listed = {item.key for item in catalog.items.values()}
    expected = set()

    def visit(item):
      if item.get("widget") in ("toggle", "option", "multiple_button") and item["key"] not in expected:
        expected.add(item["key"])
    ford = {"panels": self.schema["panels"], "vehicle_settings": {"ford": self.schema["vehicle_settings"]["ford"]}}
    _walk_all_items(ford, visit)
    # Hidden by a fixed capability: comma four only, or not on a development branch
    hidden = {"mici_hide_onroad_fade", "mici_complication", "BPComplicationEngagedOnly", "FordPrefHybridPowerFlowAlternate",
              "NavigationEnabled", "QuickBootToggle"}
    self.assertEqual(expected - listed, hidden)
    self.assertEqual(len(listed), len(catalog.items))
    self.assertIn("Blendful", listed)
    self.assertNotIn("ToyotaTSS2Smooth", listed)  # another brand's vehicle setting

  def test_more_settings_hold_every_other_user_setting(self):
    _, catalog = self.build()
    document, more = items_of(catalog, cs.MORE_PANEL)
    listed = {item.key for item in catalog.items.values()}
    # BACKUP params the schema doesn't list, with controls from their type
    self.assertEqual((more["GsmApn"]["kind"], more["GsmApn"]["format"]), ("text", "string"))
    self.assertEqual((more["PlanplusControl"]["kind"], more["PlanplusControl"]["format"]), ("text", "float"))
    self.assertEqual(more["DisablePowerDown"]["kind"], "toggle")
    self.assertNotIn("details", more["GsmApn"])  # the label already names the param; "Param GsmApn" told nobody more
    # A persistent param the device's sunnylink panel binds to a control, with that control's title and panel
    self.assertEqual(more["SunnylinkEnabled"]["label"], "Enable sunnylink")
    section = next(section for section in document["sections"] if any(item["key"] == "SunnylinkEnabled" for item in section["items"]))
    self.assertEqual(section["title"], "sunnylink")
    # JSON is shown read only; a typed number driving code reads has no range to check, so it is read only too
    self.assertEqual((more["CarPlatformBundle"]["format"], more["CarPlatformBundle"]["readOnly"]), ("json", True))
    self.assertTrue(more["PlanplusControl"]["driving"])
    self.assertEqual(more["PlanplusControl"]["disabledReason"], cs.NO_RANGE_REASON)
    self.assertNotIn("BPLaneChangeBlinkerHold", more)  # the schema lists it now, in BlueCruise Emulation
    # Never: secrets, transient state, retired or unread keys, caches, bytes
    for key in ("SecOCKey", "GithubSshKeys", "AccessToken", "DongleId", "DoReboot", "CalibrationParams", "BPRadRacerTheme",
                "BPLateralSchemeParamsMigratedV1", "custom_path_offset", "ModelManager_ModelsCache", "LiveDelay", "InitialCruiseSpeedKph"):
      self.assertNotIn(key, listed)
    self.assertTrue(all(len(section["items"]) > 0 for section in document["sections"]))
    self.assertEqual(document["sections"][-1]["title"], "Other")

  def test_preferred_wifi_network_is_a_choice_of_saved_networks(self):
    with patch("bluepilot.backend.network.utils.saved_wifi_networks", return_value=["Home", "Shop"]):
      _, catalog = self.build({"WifiFavoriteSSID": "Old cabin"})
    _, more = items_of(catalog, cs.MORE_PANEL)
    item = more["WifiFavoriteSSID"]
    self.assertEqual((item["kind"], item["label"], item["value"]), ("choice", "Preferred Wi-Fi network", "Old cabin"))
    # None first, the saved networks, then a favorite the comma no longer has saved, so the current value still shows
    self.assertEqual([(option["value"], option["label"]) for option in item["options"]],
                     [("", "None"), ("Home", "Home"), ("Shop", "Shop"), ("Old cabin", "Old cabin")])
    # NetworkManager unreachable: None and the current favorite
    with patch("bluepilot.backend.network.utils.saved_wifi_networks", return_value=[]):
      _, catalog = self.build()
    _, more = items_of(catalog, cs.MORE_PANEL)
    self.assertEqual([option["value"] for option in more["WifiFavoriteSSID"]["options"]], [""])

  def test_bluecruise_emulation_is_one_section_of_driving_settings(self):
    _, catalog = self.build({"send_hands_free_cluster_msg": True, "BPLaneChangeBlinkerHold": True})
    document, vehicle = items_of(catalog, cs.VEHICLE_PANEL)
    section = next(section for section in document["sections"] if section["title"] == "BlueCruise Emulation")
    keys = ["send_hands_free_cluster_msg", "BPLaneChangeCluster", "BPLaneChangeBlinkerHold", "BPLaneChangeOnTap"]
    # Move Over for Trucks and showing its move on the screen are its last rows
    self.assertEqual([item["key"] for item in section["items"]], keys + ["BPLaneNudge", "BPShowLaneShift"])
    for key in ("BPLaneChangeBlinkerHold", "BPLaneChangeOnTap"):
      self.assertEqual((vehicle[key]["driving"], vehicle[key]["onroad"], vehicle[key]["confirm"]), (True, True, True), key)
      self.assertFalse(vehicle[key].get("disabledReason"), key)
    # each grayed, saying why, where the car can't use it or what it needs is off
    _, vehicle = items_of(self.build({"BPLaneChangeBlinkerHold": True}, bp_blinker_hold=False, bp_cluster=False)[1],
                          cs.VEHICLE_PANEL)
    for key in keys:
      self.assertTrue(vehicle[key]["disabledReason"], key)
    _, vehicle = items_of(self.build({"BPLaneChangeBlinkerHold": False})[1], cs.VEHICLE_PANEL)
    self.assertEqual(vehicle["BPLaneChangeOnTap"]["disabledReason"], "Turn on Hold Blinker Through Lane Change first.")
    # Move Over for Trucks and its screen display need the CAN FD front radar; the display needs Move Over for Trucks on
    _, vehicle = items_of(self.build({"BPLaneNudge": True, "Blendful": True}, bp_canfd_radar=False)[1], cs.VEHICLE_PANEL)
    for key in ("BPLaneNudge", "BPShowLaneShift"):
      self.assertEqual(vehicle[key]["disabledReason"], "Requires the CAN FD front radar on this vehicle.", key)
    _, vehicle = items_of(self.build({"BPLaneNudge": False, "Blendful": True})[1], cs.VEHICLE_PANEL)
    self.assertEqual(vehicle["BPShowLaneShift"]["disabledReason"], "Turn on Move Over for Trucks first.")
    _, vehicle = items_of(self.build({"BPLaneNudge": True, "Blendful": True})[1], cs.VEHICLE_PANEL)
    self.assertFalse(vehicle["BPShowLaneShift"].get("disabledReason"))

  def test_driving_marks_come_from_the_code_that_reads_each_setting(self):
    _, catalog = self.build()
    _, toggles = items_of(catalog, "toggles")
    self.assertTrue(toggles["AlwaysOnDM"]["driving"])  # driver monitoring reads it
    _, models = items_of(catalog, "models")
    self.assertTrue(models["LagdToggle"]["driving"])
    _, more = items_of(catalog, cs.MORE_PANEL)
    self.assertFalse(more["GsmApn"].get("driving", False))

  def test_development_only_params_need_a_development_build(self):
    flags = dict(companion_params.param_flags())
    flags["GsmApn"] = companion_params.ParamFlags(flags["GsmApn"].flags | {"DEVELOPMENT_ONLY"}, "STRING")
    with patch.object(companion_params, "param_flags", return_value=flags):
      _, release = self.build(is_development=False)
      _, development = self.build(is_development=True)
    self.assertNotIn("GsmApn", {item.key for item in release.items.values()})
    self.assertIn("GsmApn", {item.key for item in development.items.values()})

  def test_bluepilot_preferences_fold_into_their_panels(self):
    _, ford = self.build()
    _, visuals = items_of(ford, "visuals")
    self.assertIn("BPSceneScenery", visuals)
    self.assertIn("BPEgpuBadge", visuals)
    self.assertNotIn("BPHideOnroadBorder", visuals)  # a Ford lists it under its vehicle settings
    _, vehicle = items_of(ford, cs.VEHICLE_PANEL)
    self.assertIn("BPHideOnroadBorder", vehicle)
    _, unseen = self.build(brand="")
    self.assertNotIn(cs.VEHICLE_PANEL, [panel["id"] for panel in unseen.panels])
    _, visuals = items_of(unseen, "visuals")
    self.assertIn("BPHideOnroadBorder", visuals)
    self.assertEqual(visuals["BPThemePack"]["kind"], "choice")
    self.assertIn("", [option["value"] for option in visuals["BPThemePack"]["options"]])
    _, device = items_of(unseen, "device")
    self.assertEqual(device["BPCustSoundsSelection"]["disabledReason"], "Turn on Use Custom Engage/Disengage Sounds first.")

  def test_vehicle_settings_are_grouped_by_their_category(self):
    _, catalog = self.build()
    document, items = items_of(catalog, cs.VEHICLE_PANEL)
    titles = [section["title"] for section in document["sections"]]
    self.assertEqual(titles[:2], ["Vehicle", "Lateral Tuning"])
    self.assertIn("Visuals", titles)
    self.assertEqual(items["FordPrefLateralControl"]["label"], "Primary Control Variable")
    self.assertTrue(items["FordPrefLateralControl"]["driving"])
    self.assertNotIn("driving", items["BPHideOnroadBorder"])
    self.assertEqual(items["custom_path_offset_curv"]["unit"], "m")
    _, toyota = self.build(brand="toyota")
    _, items = items_of(toyota, cs.VEHICLE_PANEL)
    self.assertEqual(set(items), {"ToyotaEnforceStockLongitudinal", "ToyotaEnhancedBsm", "ToyotaStopAndGoHack", "ToyotaTSS2Smooth"})

  def test_database_tuning_and_device_only_items(self):
    _, public = self.build()
    self.assertIn(cs.handle_for("FordPrefFirmwareLateral"), public.items)  # Database Tuning on any build
    _, four = self.build(model=cs.FOUR)
    self.assertIn(cs.handle_for("mici_hide_onroad_fade"), four.items)
    self.assertNotIn(cs.handle_for("mici_hide_onroad_fade"), public.items)
    # sunnylink's Developer UI section is hidden on a comma four: its DevUIInfo there is BP view's on/off, not the
    # screen positions (test_bp_view_screen_settings_are_a_display_section)
    self.assertEqual([option.value for option in four.items[cs.handle_for("DevUIInfo")].options], [0, 1])
    _, release = self.build(is_development=False, is_sp_release=False)
    self.assertNotIn(cs.handle_for("LateralManeuverMode"), release.items)
    _, items = items_of(public, "developer")
    self.assertIn("DANGER", items["LateralManeuverMode"]["attestation"])

  def test_bp_view_screen_settings_are_a_display_section(self):
    _, three_x = self.build()
    document, items = items_of(three_x, "display")
    section = next(section for section in document["sections"] if section["id"] == "bp_view")
    self.assertEqual([item["key"] for item in section["items"]],
                     ["BPViewKeepScreen", "BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly", "BPViewMeteredWifi"])
    self.assertTrue(all(items[key]["kind"] == "toggle" and items[key]["value"] is False for key in
                        ("BPViewKeepScreen", "BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly")))
    # Keeping the comma screen only adds to what the driver sees, so it needs no confirmation while driving; the three
    # settings for BP view's screen apply only with it off
    self.assertNotIn("confirm", items["BPViewKeepScreen"])
    for key in ("BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly"):
      self.assertFalse(items[key].get("disabledReason"), key)
    _, kept = items_of(self.build({"BPViewKeepScreen": True})[1], "display")
    for key in ("BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly"):
      self.assertEqual(kept[key]["disabledReason"], "Turn off Keep the comma screen first.", key)
    self.assertFalse(kept["BPViewKeepScreen"].get("disabledReason"))
    self.assertFalse(kept["BPViewMeteredWifi"].get("disabledReason"))
    # Metered Wi-Fi is on by default and, not changing how the car drives or what its screen shows, needs no confirmation
    self.assertEqual((items["BPViewMeteredWifi"]["kind"], items["BPViewMeteredWifi"]["value"]), ("toggle", True))
    self.assertNotIn("confirm", items["BPViewMeteredWifi"])
    # The comma four has the same BP view screen as the 3X, so the same five settings, and the settings for what BP view
    # shows that its own screen never draws, here: on the 3X they stay with its screen's settings
    _, four = self.build(model=cs.FOUR)
    for key in ("BPViewKeepScreen", "BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly", "BPViewMeteredWifi"):
      self.assertIn(cs.handle_for(key), four.items, key)
    four_document, four_items = items_of(four, "display")
    four_section = next(section for section in four_document["sections"] if section["id"] == "bp_view")
    self.assertEqual([item["key"] for item in four_section["items"]],
                     ["BPViewKeepScreen", "BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly", "StandstillTimer",
                      "BPParkSensors", "DevUIInfo", "BPViewMeteredWifi"])
    self.assertEqual([option["value"] for option in four_items["DevUIInfo"]["options"]], [0, 1])
    for key in ("StandstillTimer", "BPParkSensors", "DevUIInfo"):
      self.assertNotIn(key, items)  # the 3X lists them with its screen's settings
      self.assertIn(cs.handle_for(key), three_x.items, key)

  def test_handles_are_derived_from_keys_and_unique(self):
    self.assertEqual(cs.handle_for("Mads"), 0xFA7FBC)
    self.assertEqual(cs.handle_for("BPThemePack"), int.from_bytes(hashlib.sha256(b"BPThemePack").digest()[:3], "big"))
    keys = set()
    _walk_all_items(self.schema, lambda item: keys.add(item["key"]) if "key" in item else None)
    keys |= {item["key"] for _, _, _, items in cs.BP_ITEMS for item in items}
    handles = {cs.handle_for(key) for key in keys}
    self.assertEqual(len(handles), len(keys))
    self.assertNotIn(0, handles)
    self.assertTrue(all(handle < cs.HANDLE_LIMIT for handle in handles))
    self.assertEqual(cs.option_wire(True), 1)
    self.assertEqual(cs.option_wire(-1), -1)
    self.assertEqual(cs.option_wire("rad_racer"), cs.option_wire("rad_racer"))
    self.assertGreaterEqual(cs.option_wire(1.0), cs.NAMED_WIRE)

  def test_documents_fit_a_bluetooth_document(self):
    for model in (cs.THREE_X, cs.FOUR):
      _, catalog = self.build(model=model)
      documents = [catalog.index(), {"writeRevision": 1, "values": catalog.state()},
                   *(catalog.panel(number) for number in range(len(catalog.panels)))]
      for document in documents:
        self.assertLess(len(json.dumps(document, separators=(",", ":"))), 40_000)

    driving = self.build({"IsOffroad": False})[1].onroad_document()
    self.assertLess(len(json.dumps(driving, separators=(",", ":"))), 60_000)  # the live link's document limit

  def test_time_choices_read_in_whole_units(self):
    _, catalog = self.build()
    _, items = items_of(catalog, "display")
    labels = [option["label"] for option in items["InteractivityTimeout"]["options"]]
    self.assertEqual(labels[6:9], ["1 m", "1 m 10 s", "1 m 20 s"])
    self.assertEqual(len(labels), len(set(labels)))
    self.assertEqual(labels[0], "Default")
    self.assertEqual(cs.duration_label(5400), "1 h 30 m")
    for panel_number in range(len(catalog.panels)):
      for section in catalog.panel(panel_number)["sections"]:
        for item in [*section["items"], *(entry for sub in section.get("subPanels", []) for entry in sub["items"])]:
          option_labels = [option["label"] for option in item.get("options", [])]
          self.assertEqual(len(option_labels), len(set(option_labels)), item["key"])

  def test_each_blocked_setting_says_what_blocks_it(self):
    _, catalog = self.build({"BPShowConfidenceBall": False})
    blocks = catalog.blocks()
    for row in catalog.state():
      self.assertEqual(row[2] is None, str(row[0]) not in blocks, row)
    beam = cs.handle_for("BPShowMadsBeam")
    self.assertEqual(blocks[str(beam)], ["setting", cs.handle_for("BPShowConfidenceBall")])
    document = next(item for item in catalog.items.values() if item.key == "BPShowMadsBeam").document(catalog.ctx)
    self.assertEqual((document["block"], document["needs"]), ("setting", cs.handle_for("BPShowConfidenceBall")))
    _, driving = self.build({"IsOffroad": False})
    kinds = {item.key: item.block(driving.ctx) for item in driving.items.values()}
    self.assertEqual(kinds["AlwaysOnDM"], (cs.BLOCK_PARKED, None))
    parked = driving.onroad_document()["parked"]
    self.assertTrue(all(isinstance(entry["shown"], str) and entry["shown"] for entry in parked))
    self.assertEqual(next(entry for entry in parked if entry["handle"] == cs.handle_for("AlwaysOnDM"))["shown"], "Off")

  def test_defaults_are_values_the_control_can_hold(self):
    params, catalog = self.build()
    found = 0
    for item in catalog.items.values():
      document = item.document(catalog.ctx)
      if "default" not in document:
        continue
      found += 1
      default = document["default"]
      if item.kind == "toggle":
        self.assertIsInstance(default, bool)
      elif item.kind == "number":
        self.assertTrue(document["min"] <= default <= document["max"], item.key)
      else:
        self.assertIn(default, [option["value"] for option in document["options"]], item.key)
    self.assertGreater(found, 50)
    display = items_of(catalog, "display")[1]
    self.assertEqual(display["InteractivityTimeout"]["default"], params.get_default_value("InteractivityTimeout"))

  def test_state_reads_settings_that_hold_json(self):
    _, plain = self.build()
    json_items = [item for item in plain.items.values() if item.kind == "text" and cs.text_format(item.ptype) == "json"]
    self.assertTrue(json_items, "the catalog has no JSON setting to try")
    values = {item.key: {"a": [1, 2]} for item in json_items}
    _, catalog = self.build(values)
    rows = catalog.state()  # a dict value once failed the whole read: "unhashable type: 'dict'"
    shown = {row[0]: row[1] for row in rows}
    self.assertEqual(shown[json_items[0].handle], '{"a":[1,2]}')


class TestCompanionSettingsRules(unittest.TestCase):
  def context(self, values=None, **caps):
    return cs.Context(SettingsParams(values), {**FORD_CAPABILITIES, **caps}, True, True,
                      titles={"Mads": "MADS", "Mode": "Mode"}, labels={"Mode": {"0": "Off", "1": "Auto"}})

  def test_each_rule_type(self):
    ctx = self.context({"Mads": True, "SpeedLimitMode": 2})
    self.assertTrue(cs.passes({"type": "offroad_only"}, ctx))
    self.assertTrue(cs.passes({"type": "not_engaged"}, ctx))
    self.assertTrue(cs.passes({"type": "capability", "field": "brand", "equals": "ford"}, ctx))
    self.assertFalse(cs.passes({"type": "capability", "field": "torque_allowed", "equals": True}, ctx))
    self.assertTrue(cs.passes({"type": "param", "key": "Mads", "equals": True}, ctx))
    self.assertTrue(cs.passes({"type": "param_compare", "key": "SpeedLimitMode", "op": ">", "value": 1}, ctx))
    self.assertFalse(cs.passes({"type": "param_compare", "key": "SpeedLimitMode", "op": "<=", "value": 1}, ctx))
    self.assertFalse(cs.passes({"type": "not", "condition": {"type": "param", "key": "Mads", "equals": True}}, ctx))
    self.assertTrue(cs.passes({"type": "any", "conditions": [{"type": "offroad_only"}, {"type": "param", "key": "Mads", "equals": False}]}, ctx))
    self.assertFalse(cs.passes({"type": "all", "conditions": [{"type": "offroad_only"}, {"type": "param", "key": "Mads", "equals": False}]}, ctx))
    self.assertFalse(cs.passes({"type": "unknown"}, ctx))
    onroad = cs.Context(SettingsParams(), FORD_CAPABILITIES, False, True)
    self.assertFalse(cs.passes({"type": "offroad_only"}, onroad))
    self.assertFalse(cs.passes({"type": "not_engaged"}, onroad))

  def test_int_toggles_compare_like_sunnylink(self):
    ctx = self.context({"BlinkerPauseLateralControl": 1})
    self.assertTrue(cs.passes({"type": "param", "key": "BlinkerPauseLateralControl", "equals": True}, ctx))

  def test_dependencies_and_reasons(self):
    ctx = self.context({"Mads": False, "Mode": 0}, brand="", torque_allowed=False)
    ctx.car_seen = False
    param = {"type": "param", "key": "Mads", "equals": True}
    self.assertTrue(cs.is_dependency({"type": "not", "condition": {"type": "any", "conditions": [param]}}))
    self.assertFalse(cs.is_dependency({"type": "all", "conditions": [param, {"type": "offroad_only"}]}))
    self.assertEqual(cs.failure_reason(param, ctx), "Turn on MADS first.")
    self.assertEqual(cs.failure_reason({"type": "param", "key": "Mode", "equals": 1}, ctx), "Set Mode to Auto first.")
    self.assertEqual(cs.failure_reason({"type": "not", "condition": {"type": "param", "key": "Mode", "equals": 0}}, ctx),
                     "Unavailable while Mode is Off.")
    self.assertEqual(cs.failure_reason({"type": "capability", "field": "torque_allowed", "equals": True}, ctx), cs.CAR_UNKNOWN_REASON)
    ctx.car_seen = True
    self.assertIn("torque steering", cs.failure_reason({"type": "capability", "field": "torque_allowed", "equals": True}, ctx))
    self.assertEqual(cs.failure_reason({"type": "capability", "field": "device_type", "equals": "mici"}, ctx), "Only on the comma four.")
    self.assertEqual(cs.failure_reason({"type": "not", "condition": {"type": "capability", "field": "brand", "equals": "ford"}},
                                       self.context()), "Unavailable on Ford vehicles.")
    self.assertEqual(cs.failure_reason({"type": "offroad_only"}, ctx), cs.PARKED_REASON)

  def test_block_kinds_follow_the_reason(self):
    ctx = self.context({"Mads": False, "Mode": 0})
    param = {"type": "param", "key": "Mads", "equals": True}
    capability = {"type": "capability", "field": "torque_allowed", "equals": True}
    self.assertEqual(cs.failure_block(param, ctx), (cs.BLOCK_SETTING, "Mads"))
    self.assertEqual(cs.failure_block({"type": "param_compare", "key": "Mode", "op": ">=", "value": 1}, ctx), (cs.BLOCK_SETTING, "Mode"))
    self.assertEqual(cs.failure_block(capability, ctx), (cs.BLOCK_SUPPORT, None))
    self.assertEqual(cs.failure_block({"type": "offroad_only"}, ctx), (cs.BLOCK_PARKED, None))
    self.assertEqual(cs.failure_block({"type": "not", "condition": {"type": "param", "key": "Mode", "equals": 0}}, ctx),
                     (cs.BLOCK_SETTING, "Mode"))
    self.assertEqual(cs.failure_block({"type": "all", "conditions": [{"type": "offroad_only"}, param]}, ctx), (cs.BLOCK_SETTING, "Mads"))
    self.assertEqual(cs.failure_block({"type": "any", "conditions": [capability, capability]}, ctx), (cs.BLOCK_SUPPORT, None))


class TestCompanionSettingsWrites(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.schema = generate_schema()

  def write(self, params, key, wire, model=cs.THREE_X, restoring=False, confirmed=False, **caps):
    capabilities = {**FORD_CAPABILITIES, "device_type": cs.DEVICE_TYPES[model], **caps}
    catalog = cs.build(params, model, source=self.schema, caps=capabilities)
    return cs.write(params, model, cs.handle_for(key), wire, restoring=restoring, confirmed=confirmed, catalog=catalog)

  def test_while_driving_only_display_and_live_read_driving_settings_change(self):
    params = SettingsParams({"IsOffroad": False})
    self.write(params, "BPHideOnroadBorder", 1)
    self.write(params, "LongitudinalPersonality", 2, confirmed=True)
    self.write(params, "IsLdwEnabled", 0, confirmed=True)
    self.assertEqual((params.get("BPHideOnroadBorder"), params.get("LongitudinalPersonality"), params.get("IsLdwEnabled")),
                     (True, 2, False))
    with self.assertRaisesRegex(PermissionError, "Park the comma"):
      self.write(params, "BPHideOnroadBorder", 0, restoring=True)
    catalog = cs.build(params, cs.THREE_X, source=self.schema,
                       caps={**FORD_CAPABILITIES, "device_type": cs.DEVICE_TYPES[cs.THREE_X]})
    allowed = {item.key for item in catalog.items.values() if item.onroad}
    self.assertFalse(allowed & cs.PARKED_ONLY_KEYS)
    self.assertTrue({"LongitudinalPersonality", "lane_centering_strength_ang", "BPThemePack"} <= allowed)
    driving = {item.key for item in catalog.items.values() if item.onroad and item.driving}
    self.assertLessEqual(driving, cs.LIVE_DRIVING_KEYS)
    gated = [item.key for item in catalog.items.values() if item.onroad and (
      item.definition.get("needs_onroad_cycle") or any(cs._start_gated(rule) for rule in item.rules))]
    self.assertEqual(gated, [])
    by_key = {item.key: item for item in catalog.items.values()}
    self.assertEqual(by_key["AlwaysOnDM"].disabled_reason(catalog.ctx), cs.PARKED_REASON)
    self.assertIsNone(by_key["BPHideOnroadBorder"].disabled_reason(catalog.ctx))
    document = catalog.onroad_document()
    self.assertEqual({item["handle"] for item in document["items"]}, {cs.handle_for(key) for key in allowed})
    self.assertEqual(len(document["parked"]), len(catalog.items) - len(allowed))
    self.assertTrue(all("group" in item and "description" not in item for item in document["items"]))
    self.assertEqual({row[0] for row in catalog.onroad_state()}, {cs.handle_for(key) for key in allowed})

  def test_a_dangerous_change_while_driving_needs_the_drivers_confirmation(self):
    params = SettingsParams({"IsOffroad": False, "FordPrefLateralControl": 1})
    for key, wire in (("LongitudinalPersonality", 0), ("lane_centering_strength_ang", 3), ("AutoLaneChangeTimer", 0),
                      ("SpeedLimitMode", 0), ("QuietMode", 1)):
      with self.subTest(key=key), self.assertRaisesRegex(PermissionError, "Confirm this change"):
        self.write(params, key, wire)
    self.assertEqual(params.writes, [])
    self.write(params, "BPHideOnroadBorder", 1)  # display only: no confirmation
    self.write(SettingsParams(), "LongitudinalPersonality", 0)  # parked: unchanged
    catalog = cs.build(params, cs.THREE_X, source=self.schema,
                       caps={**FORD_CAPABILITIES, "device_type": cs.DEVICE_TYPES[cs.THREE_X]})
    onroad = [item for item in catalog.items.values() if item.onroad]
    unconfirmed_driving = [item.key for item in onroad if not item.confirm and (item.driving or item.key in cs.LIVE_DRIVING_KEYS)]
    self.assertEqual(unconfirmed_driving, [])
    self.assertTrue(all(item.confirm == bool(item.document(catalog.ctx).get("confirm")) for item in onroad))
    self.assertTrue(all("confirm" in doc for doc in catalog.onroad_document()["items"]
                        if doc["handle"] == cs.handle_for("LongitudinalPersonality")))

  def test_bp_view_screen_settings_change_while_driving_once_confirmed(self):
    driving = SettingsParams({"IsOffroad": False})
    for key in ("BPViewScreenOff", "BPViewHideStatus", "BPViewWarningsOnly"):
      with self.subTest(key=key), self.assertRaisesRegex(PermissionError, "Confirm this change"):
        self.write(driving, key, 1)
    self.assertEqual(driving.writes, [])
    self.write(driving, "BPViewScreenOff", 1, confirmed=True)
    self.write(SettingsParams(), "BPViewWarningsOnly", 1)  # parked: no confirmation

  def test_live_lateral_tuning_is_what_the_lateral_library_reads_every_frame(self):
    from opendbc.bluepilot_lateral.params import manifest

    lateral = {setting.key: setting.read for setting in manifest.SETTINGS}
    listed = cs.LIVE_DRIVING_KEYS & lateral.keys()
    self.assertTrue(listed)
    self.assertEqual({key for key in listed if lateral[key] != manifest.PER_FRAME}, set())

  def test_rejects_onroad_failed_capability_unknown_read_only_and_out_of_range(self):
    params = SettingsParams({"IsOffroad": False})
    for parked_only in ("AlwaysOnDM", "disable_BP_long_UI", "DisengageOnAccelerator", "OffroadMode"):
      with self.assertRaisesRegex(PermissionError, "Park the comma"):
        self.write(params, parked_only, 1)
    params = SettingsParams()
    with self.assertRaisesRegex(PermissionError, "torque steering"):
      self.write(params, "EnforceTorqueControl", 1)
    with self.assertRaisesRegex(PermissionError, "unavailable"):
      self.write(params, "NotASetting", 1)
    tuning = SettingsParams()
    self.write(tuning, "FordPrefFirmwareLateral", 1)  # Database Tuning: on any build
    self.assertEqual(tuning.writes, [("FordPrefFirmwareLateral", True)])
    with self.assertRaisesRegex(PermissionError, "on the comma"):
      self.write(params, "SshEnabled", 1)
    with self.assertRaisesRegex(ValueError, "range"):
      self.write(SettingsParams({"FordPrefLateralControl": 1}), "FordLowSpeedFactor_ang", 101)
    with self.assertRaisesRegex(ValueError, "range"):
      self.write(SettingsParams({"FordPrefLateralControl": 1}), "FordLowSpeedFactor_ang", -1)
    with self.assertRaisesRegex(ValueError, "Choice"):
      self.write(params, "LongitudinalPersonality", 7)
    with self.assertRaisesRegex(ValueError, "toggle"):
      self.write(params, "IsLdwEnabled", 2)
    with self.assertRaisesRegex(PermissionError, "Rivian"):
      self.write(SettingsParams({"Mads": True}), "MadsSteeringMode", 0, brand="rivian")
    self.assertEqual(params.writes, [])

  def test_models_panel_follows_its_rules(self):
    with self.assertRaisesRegex(PermissionError, "Non-Default model"):
      self.write(SettingsParams(), "Blendful", 1)
    params = SettingsParams()
    self.write(params, "LagdToggle", 0)
    self.assertIs(params.values["LagdToggle"], False)

  def write_text(self, params, key, text: str | bytes):
    catalog = cs.build(params, cs.THREE_X, source=self.schema, caps=FORD_CAPABILITIES)
    data = text if isinstance(text, bytes) else text.encode()
    return cs.write_text(params, cs.THREE_X, cs.handle_for(key), data, catalog=catalog)

  def test_typed_values_are_checked_against_the_param_type(self):
    params = SettingsParams()
    self.write_text(params, "GsmApn", "internet")
    self.assertEqual(params.values["GsmApn"], "internet")
    # A whole-number param edited as text. No INT param is in More settings now, so the parser is checked directly.
    whole = SimpleNamespace(ptype=SimpleNamespace(name="INT"))
    self.assertEqual(cs.parse_text(whole, " 8090"), 8090)
    for text, error in (("80.5", "whole number"), ("999999999999", "whole number"), ("3000000000", "range")):
      with self.assertRaisesRegex(ValueError, error):
        cs.parse_text(whole, text)
    for key, text, error in (("GsmApn", "a\nb", "printable"),
                             ("GsmApn", "x" * 401, "printable"), ("GsmApn", b"\xff", "printable")):
      with self.assertRaisesRegex(ValueError, error):
        self.write_text(params, key, text)
    with self.assertRaisesRegex(PermissionError, "safe range"):
      self.write_text(params, "PlanplusControl", "2")
    with self.assertRaisesRegex(PermissionError, "on the comma"):
      self.write_text(params, "CarPlatformBundle", "{}")
    with self.assertRaisesRegex(ValueError, "typed"):
      self.write_text(params, "GsmMetered", "1")
    with self.assertRaisesRegex(PermissionError, "Park the comma"):
      self.write_text(SettingsParams({"IsOffroad": False}), "GsmApn", "internet")
    self.assertEqual(params.writes, [("GsmApn", "internet")])

  def test_writes_each_param_type(self):
    params = SettingsParams({"FordPrefLateralControl": 1, "BlinkerPauseLateralControl": 0})
    self.write(params, "FordLowSpeedFactor_ang", 25)  # 0.5 + 25 * 0.01
    self.assertEqual(params.values["FordLowSpeedFactor_ang"], 0.75)
    self.write(params, "BlinkerPauseLateralControl", 1)
    self.assertEqual(params.values["BlinkerPauseLateralControl"], 1)
    self.write(params, "BlinkerMinLateralControlSpeed", 4)  # 0 + 4 * 5
    self.assertEqual(params.values["BlinkerMinLateralControlSpeed"], 20)
    self.assertIsInstance(params.values["BlinkerMinLateralControlSpeed"], int)
    self.write(params, "IsLdwEnabled", 1)
    self.assertIs(params.values["IsLdwEnabled"], True)
    self.write(params, "AutoLaneChangeTimer", -1)
    self.assertEqual(params.values["AutoLaneChangeTimer"], -1)
    self.write(params, "CustomModelPathColor", cs.option_wire("Green"))
    self.assertEqual(params.values["CustomModelPathColor"], "Green")
    self.write(params, "BPThemePack", cs.option_wire(""))
    self.assertNotIn("BPThemePack", params.values)
    with patch("bluepilot.backend.network.utils.saved_wifi_networks", return_value=["Home"]):
      self.write(params, "WifiFavoriteSSID", cs.option_wire("Home"))
      self.assertEqual(params.values["WifiFavoriteSSID"], "Home")
      self.write(params, "WifiFavoriteSSID", cs.option_wire(""))
      self.assertEqual(params.values["WifiFavoriteSSID"], "")  # as the comma's own picker clears it
      with self.assertRaises(ValueError):
        self.write(params, "WifiFavoriteSSID", cs.option_wire("Neighbor"))

  def test_restore_writes_a_value_its_parent_holds_inactive(self):
    params = SettingsParams({"BlinkerPauseLateralControl": 0})
    with self.assertRaisesRegex(PermissionError, "Pause Lateral Control with Blinker"):
      self.write(params, "BlinkerLateralReengageDelay", 3)
    self.write(params, "BlinkerLateralReengageDelay", 3, restoring=True)
    self.assertEqual(params.values["BlinkerLateralReengageDelay"], 3)
    self.assertEqual(params.values["BlinkerPauseLateralControl"], 0)
    with self.assertRaisesRegex(PermissionError, "torque steering"):
      self.write(params, "EnforceTorqueControl", 1, restoring=True)

  def test_custom_path_color(self):
    params = SettingsParams()
    catalog = cs.build(params, cs.THREE_X, source=self.schema, caps=FORD_CAPABILITIES)
    handle = cs.handle_for("CustomModelPathColor")
    with self.assertRaisesRegex(ValueError, "brighter"):
      cs.write_custom_color(params, cs.THREE_X, handle, 0x3C3C3C, catalog=catalog)
    with self.assertRaises(ValueError):
      cs.write_custom_color(params, cs.THREE_X, cs.handle_for("IsLdwEnabled"), 0x48BEF1, catalog=catalog)
    cs.write_custom_color(params, cs.THREE_X, handle, 0x48BEF1, catalog=catalog)
    self.assertEqual(params.values["CustomModelPathColor"], "#48BEF1")
    catalog = cs.build(params, cs.THREE_X, source=self.schema, caps=FORD_CAPABILITIES)
    self.assertEqual(catalog.item_state(handle), ("#48BEF1", None))


class TestCompanionParams(unittest.TestCase):
  def test_flags_and_types_match_the_params_library(self):
    from openpilot.common.params import Params
    params = Params()
    flags = companion_params.param_flags()
    self.assertGreater(sum(info.backup for info in flags.values()), 150)
    for key, info in flags.items():
      self.assertEqual(params.get_type(key).name, info.type, key)
    self.assertEqual(len(flags), len(params.all_keys()))

  def test_labels_come_from_the_device_panels(self):
    controls = companion_params.panel_controls()
    self.assertEqual(controls["SunnylinkEnabled"].panel, "sunnylink")
    self.assertTrue(controls["SunnylinkEnabled"].bound)
    self.assertFalse(controls["DoReboot"].bound)  # a button writes it

  def test_a_parse_another_caller_is_making_is_waited_for_not_repeated(self):
    import threading
    import time

    started, calls = threading.Event(), []

    def parse():
      calls.append(1)
      started.set()
      time.sleep(.2)
      return {"Key": 1}

    once = companion_params._once(parse)
    results = []
    warm = threading.Thread(target=lambda: results.append(once()))
    warm.start()
    self.assertTrue(started.wait(1))
    results.append(once())  # the phone's request, while the warm-up parses
    warm.join(1)
    self.assertEqual(len(calls), 1)
    self.assertEqual(results, [{"Key": 1}, {"Key": 1}])
    self.assertIs(results[0], results[1])

  def test_names(self):
    self.assertEqual(companion_params.humanize("BPConnectBackend"), "BP Connect Backend")
    self.assertEqual(companion_params.humanize("pc_blend_ratio_high_C_UI"), "Pc blend ratio high C UI")
    self.assertEqual(companion_params.prefix("GsmApn"), "Gsm")
    self.assertEqual(companion_params.prefix("BPUseKonik"), "BP")
    self.assertEqual(companion_params.prefix("lane_change"), "Lane")
    self.assertTrue(companion_params.SECRET.search("SecOCKey"))
    self.assertFalse(companion_params.SECRET.search("SshEnabled"))


if __name__ == "__main__":
  unittest.main()
