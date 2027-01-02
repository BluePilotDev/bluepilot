"""The onroad cases ui_frames_child.py draws: each is a name, the params it sets, the message options it drives with
and the draw methods that must run (or, as "!name", must not). Kept apart from the child so each file stays under the
lint's size limit."""


class MO:
  """Move Over for Trucks' part of ui_frames_child.py: the draws it counts on the 3X, the params it sets back between
  cases and the laneNudgeBP message."""
  counted = [("openpilot.selfdrive.ui.bp.onroad.lane_shift_bp", None, "draw_lane_shift"),
             ("openpilot.selfdrive.ui.bp.onroad.lane_shift_bp", None, "draw_shift_ribbons")]
  params = ("BPShowLaneShift", "IsMetric")

  @staticmethod
  def message(msg, opts: dict) -> None:
    nudge = msg("laneNudgeBP")  # every case, or a shift stays on
    nudge.enabled = "lane_nudge" in opts
    for k, v in opts.get("lane_nudge", {}).items():
      setattr(nudge, k, v)


def onroad_cases(family: str, theme_packs: list[str]) -> list[tuple[str, dict, dict, list[str]]]:
  """(name, params, message options, draw methods that must run; "!name": must not run)."""
  model = ["ModelRendererBP._draw_lane_lines", "ModelRendererBP._draw_path", "BlendfulRenderer.draw", "draw_polygon"]
  if family == "tici":
    hud = ["HudRendererBP._render", "SteeringWheelBP._render"]
    lead = ["ModelRendererBP._update_leads", "ChevronMetricsBP.draw_lead_status"]
    hybrid = {"FordPrefHybridBatteryStatus": True, "FordPrefHybridPowerFlow": True}
    cases = [
      ("defaults", {}, {}, model + hud + lead + ["!torque bar arc drawn"]),
      ("park sensors, something near", {"BPParkSensors": True}, {"park_aid": "near"}, model + hud + ["draw_park_sensors"]),
      ("park sensors, all clear", {"BPParkSensors": True}, {"park_aid": "clear"}, model + hud + ["!draw_park_sensors"]),
      ("park sensors off", {}, {"park_aid": "near"}, model + hud + ["!draw_park_sensors"]),
      ("park sensors, developer UI", {"BPParkSensors": True, "DevUIInfo": 3}, {"park_aid": "near"}, model + hud + ["draw_park_sensors"]),
      ("park sensors, reverse, all clear", {"BPParkSensors": True}, {"park_aid": "clear", "reverse": True},
       model + hud + ["draw_park_sensors"]),
      ("lane change animation, changing right", {"BPLaneChangeAnimation": True}, {"lane_change": ("laneChangeStarting", "right")},
       model + hud + ["ModelRendererBP._draw_lane_change", "LaneChangeOverlay.shapes", "LaneChangeOverlay.camera_shapes"]),
      ("lane change animation, waiting left, blind spot", {"BPLaneChangeAnimation": True},
       {"lane_change": ("preLaneChange", "left"), "blind_spot": True},
       model + hud + ["ModelRendererBP._draw_lane_change", "LaneChangeOverlay.camera_shapes"]),
      ("lane change animation, minimal view", {"BPLaneChangeAnimation": True, "BPHideCameraView": True},
       {"lane_change": ("laneChangeStarting", "left")},
       model + hud + ["ModelRendererBP._draw_lane_change", "!LaneChangeOverlay.camera_shapes"]),
      ("lane change animation off", {}, {"lane_change": ("laneChangeStarting", "right")},
       model + hud + ["!LaneChangeOverlay.shapes"]),
      ("lead overlay off, openpilot long", {"FordPrefShowRadarLeadOverlay": False}, {"op_long": True},
       model + hud + ["ModelRendererBP._update_leads", "ModelRendererBP._draw_lead_indicator", "ChevronMetricsBP.draw_lead_status"]),
      ("lead overlay on, openpilot long", {}, {"op_long": True}, model + hud + lead),
      ("lead tag, camera", {"FordPrefRadarOverlayStyle": 1}, {}, model + hud + lead + ["ChevronMetricsBP._draw_tag"]),
      ("lead tag, minimal view", {"FordPrefRadarOverlayStyle": 1, "BPHideCameraView": True}, {},
       model + hud + lead + ["ChevronMetricsBP._draw_tag"]),
      ("lead tag, overlay off", {"FordPrefRadarOverlayStyle": 1, "FordPrefShowRadarLeadOverlay": False}, {"op_long": True},
       model + hud + ["ModelRendererBP._draw_lead_indicator", "!ChevronMetricsBP._draw_tag"]),
      ("hybrid gauges flat", {"FordPrefHybridBatteryStatus": True, "FordPrefHybridPowerFlow": True}, {"hybrid": True}, model + hud),
      ("hybrid gauges arched", {"FordPrefHybridBatteryStatus": True, "FordPrefHybridPowerFlow": True, "FordPrefGaugeStyle": 1},
       {"hybrid": True}, model + hud),
      # with a hybrid gauge up the bar moves into the gauge container as a strip (flat) or an arc over the gauge (arched)
      ("torque bar", {"TorqueBar": True}, {}, model + hud + ["torque bar arc drawn"]),
      ("torque bar, hybrid gauges flat", {**hybrid, "TorqueBar": True}, {"hybrid": True},
       model + hud + ["torque bar strip drawn", "!torque bar arc drawn"]),
      ("torque bar, hybrid gauges arched", {**hybrid, "FordPrefGaugeStyle": 1, "TorqueBar": True}, {"hybrid": True},
       model + hud + ["torque bar arched strip drawn", "!torque bar arc drawn"]),
    ]
    # The rendered world replaces the minimal view's lines and chevron with its own scene; its path is drawn by the
    # camera view's path code (_draw_path), so the colors match
    world = {"BPHideCameraView": True, "BPDrivingScene": 1}
    scene = ["RenderedWorld.draw", "RenderedWorld._draw_road", "RenderedWorld._draw_lane_lines", "RenderedWorld._draw_roadside",
             "!ModelRendererBP._draw_lane_lines", "!BlendfulRenderer.draw"]
    cases += [
      ("rendered world", world, {}, scene + hud + lead + ["RenderedWorld.draw_lead_vehicle", "ChevronMetricsBP._draw_tag"]),
      ("park sensors, rendered world", {**world, "BPParkSensors": True}, {"park_aid": "near"}, scene + hud + ["draw_park_sensors"]),
      ("rendered world, lane change", {**world, "BPLaneChangeAnimation": True},
       {"lane_change": ("laneChangeStarting", "right")},
       scene + hud + ["LaneChangeOverlay.shapes", "!ModelRendererBP._draw_lane_change", "!LaneChangeOverlay.camera_shapes"]),
      ("rendered world, lane change off", world, {"lane_change": ("laneChangeStarting", "right")},
       scene + hud + ["!LaneChangeOverlay.shapes"]),
      ("rendered world, openpilot long, overlay off", {**world, "FordPrefShowRadarLeadOverlay": False}, {"op_long": True},
       scene + hud + lead + ["RenderedWorld.draw_lead_vehicle", "!ModelRendererBP._draw_lead_indicator", "!ChevronMetricsBP._draw_tag"]),
      ("rendered world, lead car without the overlay", {**world, "FordPrefShowRadarLeadOverlay": False}, {},
       scene + hud + ["ModelRendererBP._update_leads", "RenderedWorld.draw_lead_vehicle", "!ChevronMetricsBP.draw_lead_status"]),
      ("rendered world, dashed lines, parts off",
       {**world, "BPSceneDashedLines": True, "BPSceneRoadMotion": False, "BPSceneLeadVehicle": False},
       {}, scene + hud + ["!RenderedWorld.draw_lead_vehicle", "!ChevronMetricsBP._draw_tag"]),
      ("rendered scenery day", {**world, "BPSceneScenery": True, "BPSceneSky": 1}, {},
       scene + ["RenderedWorld._draw_hills", "RenderedWorld._draw_tree", "!RenderedWorld._draw_stars"]),
      ("rendered scenery dusk", {**world, "BPSceneScenery": True, "BPSceneSky": 2}, {},
       scene + ["RenderedWorld._draw_stars", "RenderedWorld._draw_headlights"]),
      ("rendered scenery night", {**world, "BPSceneScenery": True, "BPSceneSky": 3}, {},
       scene + ["RenderedWorld._draw_stars", "RenderedWorld._draw_headlights"]),
      ("rendered scenery auto sky, GPS at night", {**world, "BPSceneScenery": True}, {"sun": "night"},
       scene + ["RenderedWorld._draw_stars", "RenderedWorld._draw_headlights"]),
      ("rendered scenery auto sky, GPS in daylight", {**world, "BPSceneScenery": True}, {"sun": "day"},
       scene + ["RenderedWorld._draw_hills", "!RenderedWorld._draw_stars", "!RenderedWorld._draw_headlights"]),
      ("rendered scenery auto sky, no GPS", {**world, "BPSceneScenery": True}, {},
       scene + ["RenderedWorld._draw_hills", "!RenderedWorld._draw_stars"]),
      ("rendered grass only", {**world, "BPSceneGround": True}, {},
       scene + ["RenderedWorld._draw_grass", "!RenderedWorld._draw_hills"]),
      ("scenery with map roads", {**world, "BPSceneScenery": True, "BPSceneMapRoads": True}, {"map_roads": True},
       scene + ["RenderedWorld._draw_side_roads", "RenderedWorld._draw_hills"]),
      ("map roads without scenery", {**world, "BPSceneMapRoads": True}, {"map_roads": True},
       scene + ["RenderedWorld._draw_side_roads", "!RenderedWorld._draw_hills"]),
      ("map roads off", world, {"map_roads": True}, scene + ["!RenderedWorld._draw_side_roads"]),
      # the old scenic road (scene 2), before the migration moves it: still drawn with scenery
      ("old scenic road setting", {"BPHideCameraView": True, "BPDrivingScene": 2}, {},
       scene + ["RenderedWorld._draw_hills", "RenderedWorld._draw_tree"]),
      ("rendered world, disengaged", world, {"engaged": False}, ["RenderedWorld.draw"] + hud),
      ("rendered world, camera view on", {"BPDrivingScene": 1}, {}, model + hud + ["!RenderedWorld.draw"]),
      ("rendered world under rad racer", {**world, "BPThemePack": "rad_racer"}, {},
       ["RadRacerTheme.render_background", "!RenderedWorld.draw"]),
    ]
    # Move Over for Trucks' shift (BPShowLaneShift, on by default): the panel under the wheel and the ribbon over the path.
    # laneNudgeBP's offset and target are left-positive m; threatSide 1 left, 2 right; state 1 nudging, 2 holding for
    # the blind spot, 3 boxed in
    shift = ["draw_lane_shift", "draw_shift_ribbons"]
    left_from_truck = {"offset": 0.25, "target": 0.4, "threatSide": 2, "state": 1, "largeRight": True}
    hidden = ["!draw_lane_shift", "!draw_shift_ribbons"]
    cases += [
      ("move over, left from a truck", {}, {"lane_nudge": left_from_truck}, model + hud + shift),
      ("move over, right from a car", {}, {"lane_nudge": {"offset": -0.2, "target": -0.2, "threatSide": 1, "state": 1}},
       model + hud + shift),
      ("move over, holding for the blind spot", {"BlindSpot": True, "ShowBlindspotOverlay": True},
       {"lane_nudge": {**left_from_truck, "offset": 0.4, "state": 2}, "right_blind_spot": True}, model + hud + shift),
      ("move over, boxed in", {}, {"lane_nudge": {"state": 3, "largeLeft": True}},
       model + hud + ["draw_lane_shift", "!draw_shift_ribbons"]),
      ("move over, back to the middle", {}, {"lane_nudge": {"offset": 0.15}}, model + hud + shift),
      ("move over, metric", {"IsMetric": True}, {"lane_nudge": {"offset": -0.3, "target": -0.4, "threatSide": 1, "state": 1,
                                                                "largeLeft": True}}, model + hud + shift),
      ("move over, developer UI", {"DevUIInfo": 3}, {"lane_nudge": left_from_truck}, model + hud + shift),
      ("move over, rendered world", world, {"lane_nudge": left_from_truck}, scene + hud + shift),
      ("move over, shown off", {"BPShowLaneShift": False}, {"lane_nudge": left_from_truck}, model + hud + hidden),
      # Move Over for Trucks or Blendful off: radard_bp's shadow computation, nothing moves
      ("move over, not running", {}, {"lane_nudge": {**left_from_truck, "enabled": False}}, model + hud + hidden),
    ]
  else:
    # the longitudinal indicator as 7.1 drew it: only engaged with openpilot longitudinal, in the camera view's left
    # column, the car lit by the planner's lead, green on an end-to-end plan, the bars blinking on a gas override and
    # green for a moment after the personality changes
    hud = ["MiciHudRendererBP._draw_steering_wheel", "HudRenderer._draw_model_source", "!long indicator off its column"]
    long_on = {"op_long": True, "set_speed_settled": True}
    cases = [
      # upstream's comma four bar ignores the TorqueBar setting: drawn while engaged either way
      ("defaults", {}, {}, model + hud + ["!long indicator drawn", "torque bar drawn", "!MiciPowerflowGauge.draw_vertical_gauge"]),
      ("torque bar", {"TorqueBar": True}, {}, model + hud + ["torque bar drawn"]),
      ("hybrid power flow", {"FordPrefHybridPowerFlow": True}, {"hybrid": True},
       model + hud + ["MiciPowerflowGauge.draw_vertical_gauge", "!MiciPowerflowGauge.draw_circular_gauge"]),
      ("hybrid power flow, around the wheel", {"FordPrefHybridPowerFlow": True, "FordPrefHybridPowerFlowAlternate": True},
       {"hybrid": True}, model + hud + ["MiciPowerflowGauge.draw_circular_gauge", "!MiciPowerflowGauge.draw_vertical_gauge"]),
      ("openpilot long", {}, long_on,
       model + hud + ["ModelRenderer._draw_lead_indicator", "long indicator drawn", "long indicator lead lit",
                      "!long indicator green car", "!long indicator green bars", "!long indicator bars blinked"]),
      ("openpilot long, end-to-end plan", {}, {**long_on, "e2e": True},
       model + hud + ["long indicator green car", "!long indicator lead lit"]),
      ("openpilot long, gas override", {}, {**long_on, "gas_override": True}, model + hud + ["long indicator bars blinked"]),
      ("openpilot long, personality changed", {}, {**long_on, "personality_change": True},
       model + hud + ["long indicator green bars", "!long indicator bars blinked"]),
      ("openpilot long, planner has no lead", {}, {"op_long": True, "no_plan_lead": True, "set_speed_settled": True},
       model + hud + ["long indicator drawn", "!long indicator lead lit"]),
      ("openpilot long, disengaged", {}, {"op_long": True, "engaged": False}, hud + ["!long indicator drawn"]),
    ]
    cases += [
      ("navigation panel", {"NavigationEnabled": True, "NavDestination": {"latitude": 40.0, "longitude": -83.0}}, {},
       model + hud + ["NavigationPanel._render"]),
      ("navigation panel, right blind spot",
       {"NavigationEnabled": True, "NavDestination": {"latitude": 40.0, "longitude": -83.0}, "ShowBlindspotOverlay": True},
       {"right_blind_spot": True, "red_right_edge": True}, model + hud + ["NavigationPanel._render"]),
      ("not started", {}, {"started": False}, ["!ModelRendererBP._draw_lane_lines", "!MiciHudRendererBP._draw_steering_wheel"]),
      # the external GPU badge stands in for the icon while shown: off here
      ("model source icon", {"BPEgpuBadge": 0}, {"chestnut": True}, model + hud + ["model source icon drawn"]),
      ("no fade, no border", {"mici_hide_onroad_fade": True, "BPHideOnroadBorder": True}, {}, model + hud),
    ]
    # Show Confidence Ball off: no ball and no MADS beam in the side panel (the road view takes the strip)
    cases.append(("no confidence ball, MADS", {"BPShowConfidenceBall": False}, {"engaged": False, "mads": True},
                  hud + ["!ConfidenceBallBP.draw_mads_beam"]))
    renders = {1: "_render_lead_speed", 2: "_render_current_speed", 3: "_render_lead_dist", 4: "_render_lead_time",
               5: "_render_set_speed"}
    for value, method in renders.items():
      cases.append((f"complication {value}", {"mici_complication": value}, {}, model + hud + [f"MiciComplication.{method}"]))
    # Lower Right Only When Engaged: drawn while engaged, hidden while disengaged
    only = {"mici_complication": 2, "BPComplicationEngagedOnly": True}
    cases.append(("complication only when engaged, engaged", only, {}, model + hud + ["MiciComplication._render_current_speed"]))
    cases.append(("complication only when engaged, disengaged", only, {"engaged": False},
                  hud + ["!MiciComplication._render_current_speed"]))
    cases.append(("complication without the option, disengaged", {"mici_complication": 2}, {"engaged": False},
                  hud + ["MiciComplication._render_current_speed"]))
    # the Dashboard theme: an instrument panel in place of the road view, the model and the HUD
    dash = ["DashboardMici._draw_long", "DashboardMici._draw_wheel", "DashboardMici._draw_info", "TargetWheelAngle.update",
            "!ModelRendererBP._draw_lane_lines", "!MiciHudRendererBP._draw_steering_wheel", "!long indicator drawn"]
    cases += [
      # follow distance only in the external GPU's place when there is none
      ("dashboard", {"BPThemePack": "dashboard"}, {}, dash + ["DashboardMici._draw_follow", "!egpu icon drawn", "!DashboardMici._draw_egpu"]),
      ("dashboard, openpilot long", {"BPThemePack": "dashboard"}, {"op_long": True}, dash),
      ("dashboard, disengaged", {"BPThemePack": "dashboard"}, {"engaged": False}, dash),
      ("dashboard, MADS", {"BPThemePack": "dashboard"}, {"engaged": False, "mads": True}, dash),
      ("dashboard, auto seasonal", {"BPThemePack": "dashboard", "BPThemeAutoSeasonal": True}, {}, dash),
      ("dashboard, blind spot", {"BPThemePack": "dashboard", "BlindSpot": True, "ShowBlindspotOverlay": True},
       {"blind_spot": True}, dash + ["BlindspotRendererMixin._draw_blindspot_screen_edges"]),
      ("dashboard, chestnut, badge", {"BPThemePack": "dashboard"}, {"chestnut": True},
       dash + ["EgpuBadgeBP.draw", "DashboardMici._draw_egpu", "!egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, chestnut", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"chestnut": True, "chestnut_state": "ACTIVE"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, chestnut loading", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"chestnut": True, "chestnut_state": "LOADING"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, chestnut failed", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"chestnut": True, "chestnut_state": "FAILED"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, JetLink", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"jetlink": "active"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, JetLink preparing", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"jetlink": "preparing"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, JetLink failed", {"BPThemePack": "dashboard", "BPEgpuBadgeStyle": 1}, {"jetlink": "failed"},
       dash + ["egpu icon drawn", "!DashboardMici._draw_follow"]),
      ("dashboard, not started", {"BPThemePack": "dashboard"}, {"started": False}, ["!DashboardMici._draw_long"]),
    ]
  cases += [
    ("additional radar tracks", {"BPShowRadarTracks": True}, {"tracks": True}, model + hud + ["camera_points"]),
    ("radar tracks off", {}, {"tracks": True}, model + hud + ["!camera_points"]),
    ("rad racer", {"BPThemePack": "rad_racer"}, {},
     ["RadRacerTheme.render_background", "RadRacerTheme.render_foreground"] +
     (["!torque bar drawn"] if family == "mici" else [])),
    ("rad racer, openpilot long", {"BPThemePack": "rad_racer"}, {"op_long": True},
     ["RadRacerTheme.render_background", "RadRacerTheme.render_foreground"] +
     (["!ModelRenderer._draw_lead_indicator"] if family == "mici" else [])),
    ("wheel comma four, still", {"BPSteeringWheelIconStyle": 0, "BPAnimateSteeringWheel": False}, {}, model + hud),
    ("wheel comma 3X, animated", {"BPSteeringWheelIconStyle": 1, "BPAnimateSteeringWheel": True}, {}, model + hud),
    ("wheel comma 3X, still", {"BPSteeringWheelIconStyle": 1, "BPAnimateSteeringWheel": False}, {}, model + hud),
    # the hand on the wheel while the driver steers (BPShowWheelHand): on each wheel style, in the brake color, none on a
    # theme pack wheel without its own hand, and none with the setting off
    ("hand while steering", {"BPShowWheelHand": True}, {"steering_pressed": True}, model + hud),
    ("hand while steering, other wheel style", {"BPShowWheelHand": True, "BPSteeringWheelIconStyle": 0 if family == "tici" else 1},
     {"steering_pressed": True}, model + hud),
    ("hand while steering, braking", {"BPShowWheelHand": True, "ShowBrakeStatus": True}, {"steering_pressed": True, "brakes": True},
     model + hud),
    ("hand while steering, theme pack wheel", {"BPShowWheelHand": True, "BPThemePack": "christmas_week"},
     {"steering_pressed": True}, model + hud),
    ("hand off, steering", {"BPShowWheelHand": False}, {"steering_pressed": True}, model + hud),
    ("lateral mode letter", {"BpShowLateralControl": True}, {}, model + hud),
    ("lateral mode, path angle on", {"BpShowLateralControl": True}, {"path_angle": 0.0}, model + hud),
    ("lateral mode, path angle steering", {"BpShowLateralControl": True}, {"path_angle": 0.05}, model + hud),
    ("disengaged, not engageable", {}, {"engaged": False}, hud),
    ("MADS, beam", {}, {"engaged": False, "mads": True}, hud + ["ConfidenceBallBP.draw_mads_beam"]),
    ("MADS, no beam", {"BPShowMadsBeam": False}, {"engaged": False, "mads": True}, hud + ["!ConfidenceBallBP.draw_mads_beam"]),
    ("blind spot detected", {"BlindSpot": True, "ShowBlindspotOverlay": True}, {"blind_spot": True},
     model + hud + ["BlindspotRendererMixin._draw_blindspot_screen_edges"] +
     (["BlindSpotIndicators.render"] if family == "mici" else [])),
    ("brake status", {"ShowBrakeStatus": True}, {"brakes": True}, model + hud),
    ("model path color preset", {"CustomModelPathColor": "BP Blue"}, {}, model + hud + ["model path gradient"]),
    ("model path color hex", {"CustomModelPathColor": "#FF334B"}, {}, model + hud + ["model path gradient"]),
    ("rainbow lines and path", {"BPRainbowLines": True, "RainbowMode": True}, {}, model + hud),
    ("minimal view, no border", {"BPHideCameraView": True, "BPHideOnroadBorder": True}, {}, model + hud),
  ]
  # The external GPU badge, the default style (BPEgpuBadgeStyle 0): shown for a chestnut in any state with the badge on
  # (which state depends on whether this machine has the big model built; Warnings by state is in test_egpu_badge.py);
  # on the comma four it stands in for the chestnut icon
  icon = ["!model source icon drawn"] if family == "mici" else []
  # the comma four's HUD leaves out its chestnut icon (HudRenderer._draw_model_source) while the badge or icon is drawn
  hud_badge = [m for m in hud if m != "HudRenderer._draw_model_source"]
  cases += [
    ("egpu badge, chestnut", {}, {"chestnut": True}, model + hud_badge + ["EgpuBadgeBP.draw", "!egpu icon drawn"] + icon),
    ("egpu badge, chestnut, heat bar", {"BPEgpuBadgeBar": True}, {"chestnut": True},
     model + hud_badge + ["EgpuBadgeBP.draw"]),
    ("egpu badge off, chestnut", {"BPEgpuBadge": 0}, {"chestnut": True}, model + hud + ["!EgpuBadgeBP.draw", "!egpu icon drawn"]),
    ("egpu badge warnings only, no external GPU", {"BPEgpuBadge": 2}, {}, model + hud + ["!EgpuBadgeBP.draw"]),
    ("egpu badge, no external GPU", {}, {}, model + hud + ["!EgpuBadgeBP.draw"]),
    ("egpu badge, rad racer", {"BPThemePack": "rad_racer"}, {"chestnut": True},
     ["RadRacerTheme.render_background", "EgpuBadgeBP.draw"]),
  ]
  if family == "tici":
    cases.append(("egpu badge, developer UI", {"DevUIInfo": 3}, {"chestnut": True}, model + hud_badge + ["EgpuBadgeBP.draw"]))
  else:
    cases.append(("egpu badge, lower right display on", {"mici_complication": 2}, {"chestnut": True},
                  model + hud_badge + ["EgpuBadgeBP.draw", "MiciComplication._render_current_speed"]))
  # The eGPU icon (BPEgpuBadgeStyle 1): drawn while the big model runs or loads, and when it failed, with the badge
  # setting on (a failure shows with it off), never with the badge. JetLink's badge in every state is test_egpu_badge.py's.
  icon_style = {"BPEgpuBadgeStyle": 1}
  driving = {"chestnut": True, "chestnut_state": "ACTIVE"}
  cases += [
    ("egpu icon, big model driving", icon_style, driving, model + hud_badge + ["egpu icon drawn", "!EgpuBadgeBP.draw"] + icon),
    ("egpu icon, big model loading", icon_style, {**driving, "chestnut_state": "LOADING"}, model + hud_badge + ["egpu icon drawn"]),
    ("egpu icon, big model failed", {**icon_style, "BPEgpuBadge": 0}, {**driving, "chestnut_state": "FAILED"},
     model + hud_badge + ["egpu icon drawn"]),
    ("egpu icon off, big model driving", {**icon_style, "BPEgpuBadge": 0}, driving, model + hud + ["!egpu icon drawn"]),
    ("egpu icon, no external GPU", icon_style, {}, model + hud + ["!egpu icon drawn", "!EgpuBadgeBP.draw"]),
    ("egpu icon, rad racer", {**icon_style, "BPThemePack": "rad_racer"}, driving,
     ["RadRacerTheme.render_background", "egpu icon drawn", "!EgpuBadgeBP.draw"]),
  ]
  # JetLink's states on the same icon (LINK where the wattage goes), the link on with no chestnut
  cases += [
    ("egpu icon, JetLink driving", icon_style, {"jetlink": "active"}, model + hud_badge + ["egpu icon drawn"]),
    ("egpu icon, JetLink preparing", icon_style, {"jetlink": "preparing"}, model + hud_badge + ["egpu icon drawn"]),
    ("egpu icon, JetLink connecting", icon_style, {"jetlink": "connecting"}, model + hud_badge + ["egpu icon drawn"]),
    ("egpu badge, JetLink connecting", {}, {"jetlink": "connecting"}, model + hud_badge + ["EgpuBadgeBP.draw", "!egpu icon drawn"]),
    ("egpu icon, JetLink failed", icon_style, {"jetlink": "failed"}, model + hud_badge + ["egpu icon drawn"]),
  ]
  if family == "tici":
    cases.append(("egpu icon, developer UI", {**icon_style, "DevUIInfo": 3}, driving, model + hud_badge + ["egpu icon drawn"]))
  else:
    cases.append(("egpu icon, lower right display on", {**icon_style, "mici_complication": 2}, driving,
                  model + hud_badge + ["egpu icon drawn", "MiciComplication._render_current_speed"]))
  # BP view shows the drive on the phone: each device's "BP view is on your phone" screen, with and without its settings
  # (bpview_screen.py), and no road
  off_phone = ["!ModelRendererBP._draw_path", "!BlendfulRenderer.draw"]
  cases += [
    ("bp view on the phone", {}, {"bp_view": True}, off_phone),
    ("bp view on the phone, status hidden, warnings only", {"BPViewHideStatus": True, "BPViewWarningsOnly": True},
     {"bp_view": True}, off_phone),
  ]
  # the comma four's torque bar isn't drawn while a theme is active
  no_bar = ["!torque bar drawn"] if family == "mici" else []
  cases += [(f"theme pack {name}", {"BPThemePack": name}, {}, model + hud + no_bar) for name in theme_packs]
  return cases
