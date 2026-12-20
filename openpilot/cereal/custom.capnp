using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

struct ModularAssistiveDrivingSystem {
  state @0 :ModularAssistiveDrivingSystemState;
  enabled @1 :Bool;
  active @2 :Bool;
  available @3 :Bool;

  enum ModularAssistiveDrivingSystemState {
    disabled @0;
    paused @1;
    enabled @2;
    softDisabling @3;
    overriding @4;
  }
}

struct IntelligentCruiseButtonManagement {
  state @0 :IntelligentCruiseButtonManagementState;
  sendButton @1 :SendButtonState;
  vTarget @2 :Float32;

  enum IntelligentCruiseButtonManagementState {
    inactive @0;      # No button press or default state
    preActive @1;     # Pre-active state before transitioning to increasing or decreasing
    increasing @2;    # Increasing speed
    decreasing @3;    # Decreasing speed
    holding @4;       # Holding steady speed
  }

  enum SendButtonState {
    none @0;
    increase @1;
    decrease @2;
  }
}

# BluePilot: what the Ford 4-signal lateral in opendbc needs from modelV2 / vehicleParameters /
# lateralDelay each frame. Filled in controlsd_ext so opendbc never subscribes to messaging.
struct LateralInputs {
  valid @0 :Bool;                    # producer saw model + vehicle params and filled every field below
  pathYawRate @1 :List(Float32);     # modelV2.orientationRate.z
  pathX @2 :List(Float32);           # modelV2.position.x
  pathY @3 :List(Float32);           # modelV2.position.y
  laneLineLeftX @4 :List(Float32);   # modelV2.laneLines[1]
  laneLineLeftY @5 :List(Float32);
  laneLineRightX @6 :List(Float32);  # modelV2.laneLines[2]
  laneLineRightY @7 :List(Float32);
  laneLineProbs @8 :List(Float32);
  laneLineStds @9 :List(Float32);
  laneChangeState @10 :UInt8;        # modelV2.meta.laneChangeState
  laneChangeDirection @11 :UInt8;    # modelV2.meta.laneChangeDirection
  steerRatio @12 :Float32;           # vehicleParameters
  stiffnessFactor @13 :Float32;
  roll @14 :Float32;
  angleOffsetDeg @15 :Float32;
  lateralDelay @16 :Float32;         # lateralDelay.lateralDelay
  pandaLateralAllowed @17 :Bool = true;  # pandaStates: every panda allows lateral control
  safetyTxBlocked @18 :UInt32;       # pandaStates.safetyTxBlocked, summed over the pandas
  pandaCarSafety @19 :Bool = true;   # pandaStates: current, and every panda runs a car's safety mode
  inLaneNudge @20 :Float32;          # laneNudgeBP.offset while it steers (m, left-positive), else 0
}

# Same struct as Log.RadarState.LeadData
struct LeadData {
  dRel @0 :Float32;
  yRel @1 :Float32;
  vRel @2 :Float32;
  aRel @3 :Float32;
  vLead @4 :Float32;
  dPath @6 :Float32;
  vLat @7 :Float32;
  vLeadK @8 :Float32;
  aLeadK @9 :Float32;
  fcw @10 :Bool;
  status @11 :Bool;
  aLeadTau @12 :Float32;
  modelProb @13 :Float32;
  radar @14 :Bool;
  radarTrackId @15 :Int32 = -1;

  aLeadDEPRECATED @5 :Float32;
}

struct SelfdriveStateSP @0x81c2f05a394cf4af {
  mads @0 :ModularAssistiveDrivingSystem;
  intelligentCruiseButtonManagement @1 :IntelligentCruiseButtonManagement;
  buttonsPressed @2 :UInt16;
  buttonsReleaseToggle @3 :UInt16;

  enum AudibleAlert {
    none @0;

    engage @1;
    disengage @2;
    refuse @3;

    warningSoft @4;
    warningImmediate @5;

    prompt @6;
    promptRepeat @7;
    promptDistracted @8;

    # unused, these are reserved for upstream events so we don't collide
    reserved9 @9;
    reserved10 @10;
    reserved11 @11;
    reserved12 @12;
    reserved13 @13;
    reserved14 @14;
    reserved15 @15;
    reserved16 @16;
    reserved17 @17;
    reserved18 @18;
    reserved19 @19;
    reserved20 @20;
    reserved21 @21;
    reserved22 @22;
    reserved23 @23;
    reserved24 @24;
    reserved25 @25;
    reserved26 @26;
    reserved27 @27;
    reserved28 @28;
    reserved29 @29;
    reserved30 @30;

    promptSingleLow @31;
    promptSingleHigh @32;
  }
}

struct ModelManagerSP @0xaedffd8f31e7b55d {
  activeBundle @0 :ModelBundle;
  selectedBundle @1 :ModelBundle;
  availableBundles @2 :List(ModelBundle);

  struct DownloadUri {
    uri @0 :Text;
    sha256 @1 :Text;
  }

  enum DownloadStatus {
    notDownloading @0;
    downloading @1;
    downloaded @2;
    cached @3;
    failed @4;
    verifying @5;
  }

  struct DownloadProgress {
    status @0 :DownloadStatus;
    progress @1 :Float32;
    eta @2 :UInt32;
    speed @3 :Float32;
    canceling @4 :Bool;
    resuming @5 :Bool;
  }

  struct Chunk {
    fileName @0 :Text;
    sha256 @1 :Text;
  }

  struct Artifact {
    fileName @0 :Text;
    downloadUri @1 :DownloadUri;
    downloadProgress @2 :DownloadProgress;
    chunks @3 :List(Chunk);
  }

  struct Model {
    type @0 :Type;
    artifact @1 :Artifact;  # Main artifact
    metadata @2 :Artifact;  # Metadata artifact

    enum Type {
      supercombo @0;
      navigation @1;
      vision @2;
      policy @3;
      offPolicy @4;
      onPolicy @5;
      chunked @6;
    }
  }

  enum Runner {
    snpe @0;
    tinygrad @1;
    stock @2;
  }

  struct Override {
    key @0 :Text;
    value @1 :Text;
  }

  struct ModelBundle {
    index @0 :UInt32;
    internalName @1 :Text;
    displayName @2 :Text;
    models @3 :List(Model);
    status @4 :DownloadStatus;
    generation @5 :UInt32;
    environment @6 :Text;
    runner @7 :Runner;
    is20hz @8 :Bool;
    ref @9 :Text;
    minimumSelectorVersion @10 :UInt32;
    overrides @11 :List(Override);
  }
}

struct LongitudinalPlanSP @0xf35cc4560bbf6ec2 {
  longitudinalPlanSource @1 :LongitudinalPlanSource;
  smartCruiseControl @2 :SmartCruiseControl;
  speedLimit @3 :SpeedLimit;
  vTarget @4 :Float32;
  aTarget @5 :Float32;
  events @6 :List(OnroadEventSP.Event);
  e2eAlerts @7 :E2eAlerts;

  deprecated :group {
    dec @0 :DynamicExperimentalControlDEPRECATED;
  }

  struct DynamicExperimentalControlDEPRECATED {
    state @0 :DynamicExperimentalControlState;
    enabled @1 :Bool;
    active @2 :Bool;

    enum DynamicExperimentalControlState {
      acc @0;
      blended @1;
    }
  }

  struct SmartCruiseControl {
    vision @0 :Vision;
    map @1 :Map;

    struct Vision {
      state @0 :VisionState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      currentLateralAccel @3 :Float32;
      maxPredictedLateralAccel @4 :Float32;
      enabled @5 :Bool;
      active @6 :Bool;
    }

    struct Map {
      state @0 :MapState;
      vTarget @1 :Float32;
      aTarget @2 :Float32;
      enabled @3 :Bool;
      active @4 :Bool;
    }

    enum VisionState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on vision range.
      entering @2; # A substantial turn is predicted ahead, adapting speed to turn comfort levels.
      turning @3; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      leaving @4; # Road ahead straightens. Start to allow positive acceleration.
      overriding @5; # System overriding with manual control.
    }

    enum MapState {
      disabled @0; # System disabled or inactive.
      enabled @1; # No predicted substantial turn on map range.
      turning @2; # Actively turning. Managing acceleration to provide a roll on turn feeling.
      overriding @3; # System overriding with manual control.
    }
  }

  struct SpeedLimit {
    resolver @0 :Resolver;
    assist @1 :Assist;

    struct Resolver {
      speedLimit @0 :Float32;
      distToSpeedLimit @1 :Float32;
      source @2 :Source;
      speedLimitOffset @3 :Float32;
      speedLimitLast @4 :Float32;
      speedLimitFinal @5 :Float32;
      speedLimitFinalLast @6 :Float32;
      speedLimitValid @7 :Bool;
      speedLimitLastValid @8 :Bool;
    }

    struct Assist {
      state @0 :AssistState;
      enabled @1 :Bool;
      active @2 :Bool;
      vTarget @3 :Float32;
      aTarget @4 :Float32;
    }

    enum Source {
      none @0;
      car @1;
      map @2;
    }

    enum AssistState {
      disabled @0;
      inactive @1; # No speed limit set or not enabled by parameter.
      preActive @2;
      pending @3; # Awaiting new speed limit.
      adapting @4; # Reducing speed to match new speed limit.
      active @5; # Cruising at speed limit.
    }
  }

  enum LongitudinalPlanSource {
    cruise @0;
    sccVision @1;
    sccMap @2;
    speedLimitAssist @3;
  }

  struct E2eAlerts {
    greenLightAlert @0 :Bool;
    leadDepartAlert @1 :Bool;
  }
}

struct OnroadEventSP @0xda96579883444c35 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool; # alerts presented regardless of openpilot state
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    lkasEnable @0;
    lkasDisable @1;
    manualSteeringRequired @2;
    manualLongitudinalRequired @3;
    silentLkasEnable @4;
    silentLkasDisable @5;
    silentBrakeHold @6;
    silentWrongGear @7;
    silentReverseGear @8;
    silentDoorOpen @9;
    silentSeatbeltNotLatched @10;
    silentParkBrake @11;
    controlsMismatchLateral @12;
    hyundaiRadarTracksConfirmed @13;
    experimentalModeSwitchedDEPRECATED @14;
    wrongCarModeAlertOnly @15;
    pedalPressedAlertOnly @16;
    laneTurnLeft @17;
    laneTurnRight @18;
    speedLimitPreActive @19;
    speedLimitActive @20;
    speedLimitChanged @21;
    speedLimitPending @22;
    e2eChime @23;
    laneChangeRoadEdge @24;
    bigModelReady @25;
  }
}

struct CarParamsSP @0x80ae746ee2596b11 {
  flags @0 :UInt32;        # flags for car specific quirks in sunnypilot
  safetyParam @1 : Int16;  # flags for sunnypilot's custom safety flags
  pcmCruiseSpeed @3 :Bool;
  intelligentCruiseButtonManagementAvailable @4 :Bool;
  enableGasInterceptor @5 :Bool;
  lateralInputsRequired @6 :Bool;  # BluePilot: the host fills CarControlSP.lateralInputs and params

  neuralNetworkLateralControl @2 :NeuralNetworkLateralControl;

  struct NeuralNetworkLateralControl {
    model @0 :Model;
    fuzzyFingerprint @1 :Bool;

    struct Model {
      path @0 :Text;
      name @1 :Text;
    }
  }
}

struct CarControlSP @0xa5cd762cd951a455 {
  mads @0 :ModularAssistiveDrivingSystem;
  params @1 :List(Param);
  leadOne @2 :LeadData;
  leadTwo @3 :LeadData;
  intelligentCruiseButtonManagement @4 :IntelligentCruiseButtonManagement;
  lateralInputs @5 :LateralInputs;  # BluePilot: per-frame inputs for the Ford 4-signal lateral

  struct Param {
    key @0 :Text;
    type @2 :ParamType;
    value @3 :Data;

    valueDEPRECATED @1 :Text; # The data type change may cause issues with backwards compatibility.
  }

  enum ParamType {
    string @0;
    bool @1;
    int @2;
    float @3;
    time @4;
    json @5;
    bytes @6;
  }
}

struct BackupManagerSP @0xf98d843bfd7004a3 {
  backupStatus @0 :Status;
  restoreStatus @1 :Status;
  backupProgress @2 :Float32;
  restoreProgress @3 :Float32;
  lastError @4 :Text;
  currentBackup @5 :BackupInfo;
  backupHistory @6 :List(BackupInfo);

  enum Status {
    idle @0;
    inProgress @1;
    completed @2;
    failed @3;
  }

  struct Version {
    major @0 :UInt16;
    minor @1 :UInt16;
    patch @2 :UInt16;
    build @3 :UInt16;
    branch @4 :Text;
  }

  struct MetadataEntry {
    key @0 :Text;
    value @1 :Text;
    tags @2 :List(Text);
  }

  struct BackupInfo {
    deviceId @0 :Text;
    version @1 :UInt32;
    config @2 :Text;
    isEncrypted @3 :Bool;
    createdAt @4 :Text;  # ISO timestamp
    updatedAt @5 :Text;  # ISO timestamp
    sunnypilotVersion @6 :Version;
    backupMetadata @7 :List(MetadataEntry);
  }
}

struct CarStateSP @0xb86e6369214c01c8 {
  speedLimit @0 :Float32;
}

struct LiveMapDataSP @0xf416ec09499d9d19 {
  speedLimitValid @0 :Bool;
  speedLimit @1 :Float32;
  speedLimitAheadValid @2 :Bool;
  speedLimitAhead @3 :Float32;
  speedLimitAheadDistance @4 :Float32;
  roadName @5 :Text;
}

struct ModelDataV2SP @0xa1680744031fdb2d {
  laneTurnDirection @0 :TurnDirection;
  leftLaneChangeEdgeBlock @1 :Bool;
  rightLaneChangeEdgeBlock @2 :Bool;
  blendfulCurvature @3 :Float32;
  blendfulTrust @4 :Float32;
  modelCurvature @5 :Float32;
  blendfulGoingAround @6 :Bool;
  blendfulLeftProb @7 :Float32;
  blendfulRightProb @8 :Float32;
  blendfulLaneWidth @9 :Float32;

  enum TurnDirection {
    none @0;
    turnLeft @1;
    turnRight @2;
  }
}

struct GpsLocationSP @0xcb9fd56c7057593a {
  latitude @0 :Float64;
  longitude @1 :Float64;
  speed @2 :Float32;
  bearingDeg @3 :Float32;
  horizontalAccuracy @4 :Float32;  # m
  bearingAccuracyDeg @5 :Float32;
  hasFix @6 :Bool;
  gpsOK @7 :Bool;  # a raw fix arrived in the last 2 s
  fused @8 :Bool;  # false while passing the raw fix through
}

# BluePilot: JetLink's big model as modeld saw it, every model frame, for logs and route review (D2 b; claims the
# CustomReserved11 slot). Which model drove a frame is modelV2.big. bluepilot/jetlink_adapter/telemetry.py fills it
struct ModelDataV2BP @0xc2243c65e0340384 {
  acceleratorState @0 :AcceleratorState;  # jetlink.openpilot STATES; none with the link off or no usable JetLink
  handovers @1 :UInt32;  # swaps and hand-backs since this modeld started: each step is a change of driving model
  # while the big model drives (valid false otherwise): the host's health from its last answer that carried it, about
  # once a second, and the link's numbers for the last frame
  host @2 :HostTelemetry;
  link @3 :LinkStats;

  # JetLink's server telemetry (a Jetson's TegraTelemetry); a field the host does not send stays 0
  struct HostTelemetry {
    valid @0 :Bool;
    tempC @1 :Float32;         # junction (tj) or GPU zone
    memoryTempC @2 :Float32;   # SoC or CPU zone
    powerW @3 :Float32;        # the board's input
    powerLimitW @4 :Float32;   # the power mode's budget
    supplyMv @5 :UInt32;
    supplyMa @6 :UInt32;
    gpuLoadPct @7 :UInt8;
    gpuClockMhz @8 :UInt32;
    fanRpm @9 :UInt32;
  }

  # the frame as the server timed it, and the link's counts since the big model took over
  struct LinkStats {
    valid @0 :Bool;
    serverGpuMs @1 :Float32;
    serverQueueMs @2 :Float32;
    serverTotalMs @3 :Float32;  # excludes USB
    heldFrames @4 :UInt32;      # late replies: the previous output published again
    overFrames @5 :UInt32;      # frames past the 50 ms budget
    framesLost @6 :UInt32;      # frames sent and never answered
  }

  # zoompilot's ModelDataV2ZP.AcceleratorState ordinals, so one reader serves both forks' logs
  enum AcceleratorState {
    none @0;
    joining @1;      # the big model is being prepared or connected
    running @2;      # the big model drives
    retrying @3;     # the link dropped; the small model drives while it reconnects
    unavailable @4;  # the big model cannot run on this device or link
    ready @5;        # link up and the big model loaded, waiting for a window to switch (re-engage)
  }
}
# End BluePilot

# BluePilot: BluePilot's own onroad events, which selfdrived turns into alerts beside sunnypilot's (claims the
# CustomReserved12 slot). JetLink's two first (bluepilot/selfdrive/selfdrived/events_bp.py)
struct OnroadEventBP @0x9ccdc8676701b412 {
  events @0 :List(Event);

  struct Event {
    name @0 :EventName;

    # event types, as OnroadEventSP.Event
    enable @1 :Bool;
    noEntry @2 :Bool;
    warning @3 :Bool;
    userDisable @4 :Bool;
    softDisable @5 :Bool;
    immediateDisable @6 :Bool;
    preEnable @7 :Bool;
    permanent @8 :Bool;
    overrideLateral @10 :Bool;
    overrideLongitudinal @9 :Bool;
  }

  enum EventName {
    bigModelAvailable @0;  # JetLink: the big model is ready while engaged; re-engage to switch to it
    bigModelLinkLost @1;   # JetLink: the big model's link fell while engaged; the small model drives on
  }
}
# End BluePilot

struct ControllerStateBP @0xcd96dafb67a082d0 {
  lateralUncertainty @0 :Float32;  # BluePilot: lateral uncertainty for angleState (e.g. torque bar)
  # BluePilot: lateral rate-limit diagnostics (troubleshooting)
  angleRateLimited     @1 :Bool;  # angle mode: the path_angle soft-ROC clip actually bit this frame
  curvatureRateLimited @2 :Bool;  # would the equivalent curvature have been rate-limited by lateral_curv_ext (sim)
  # BluePilot: did the current_curvature +- CURVATURE_ERROR clip constrain the commanded curvature
  # this frame (deviation from measured, not rate-of-change)? Set by whichever strategy is active
  # (lateral_curv_ext.py or lateral_angle_ext.py) -- tells you what limited a maneuver: ROC
  # (angleRateLimited) vs deviation from current curvature (this).
  curvatureDeviationLimited @3 :Bool;
  humanTurnLateralPaused @4 :Bool;  # angle mode: lateral forced inactive (mode 0) during a manual turn
  stallBlipActive @5 :Bool;  # angle mode: brief mode-0 pulse resetting PSCM authority after a post-override stall

  # BluePilot: full BluePilot-menu settings snapshot, for PlotJuggler/route analysis without
  # reading logs. "bms" = BluePilot Menu Setting. One field per on-device menu item (TICI + MICI
  # union); refreshed on a cache interval, not every frame -- see bp_card_publisher.py.
  # CONVENTION: when adding a new menu item, add a field here and publish it in
  # bp_card_publisher.py. When removing a menu item, rename the field to bmsRemovedSpareNN (keep
  # the @N slot occupied -- never renumber or reuse a retired field's ordinal).

  # --- System ---
  bmsUiDebugLogging @6 :Bool;  # BPUIDebugLog
  bmsConnectBackend @7 :UInt8;  # BPConnectBackend: 0=Comma Connect, 1=Konik Stable, 2=Offline Mode
  bmsRemovedSpare8 @8 :Bool;  # was EnableWebRoutesServer (BP Portal, removed)
  bmsPreferredWifiNetwork @9 :Text;  # WifiFavoriteSSID

  # --- Vehicle ---
  bmsShowBlueCruiseUiOnCluster @10 :Bool;  # send_hands_free_cluster_msg
  bmsTwelveVBatteryLimit @11 :Float32;  # vbatt_pause_charging

  # --- Visuals ---
  bmsHideOnroadBorder @12 :Bool;  # BPHideOnroadBorder
  bmsDisableLaneLineStatusColor @13 :Bool;  # BPDisableLaneLineStatusColor
  bmsMinimalDrivingView @14 :Bool;  # BPHideCameraView
  bmsEightBitRacerTheme @15 :Bool;  # BPRadRacerTheme (TICI only)
  bmsRainbowLaneLines @16 :Bool;  # BPRainbowLines
  bmsShowBlindspotOverlay @17 :Bool;  # ShowBlindspotOverlay
  bmsShowBrakeStatus @18 :Bool;  # ShowBrakeStatus
  bmsShowConfidenceBall @19 :Bool;  # BPShowConfidenceBall (both devices)
  bmsAnimateSteeringWheel @20 :Bool;  # BPAnimateSteeringWheel
  bmsWheelIconStyle @21 :UInt8;  # BPSteeringWheelIconStyle: 0=Comma 4, 1=Comma 3x
  bmsShowRadarLeadOverlay @22 :Bool;  # FordPrefShowRadarLeadOverlay
  bmsRadarOverlaySize @23 :UInt8;  # FordPrefRadarOverlaySize: 0=small, 1=medium, 2=large
  bmsShowHybridBatteryStatus @24 :Bool;  # FordPrefHybridBatteryStatus
  bmsShowHybridPowerFlow @25 :Bool;  # FordPrefHybridPowerFlow
  bmsHybridDriveGaugeSize @26 :UInt8;  # FordPrefHybridDriveGaugeSize: 1=small, 2=large
  bmsHybridGaugeStyle @27 :UInt8;  # FordPrefGaugeStyle: 0=flat, 1=arched (TICI only)
  bmsHybridPowerFlowStyleRound @28 :Bool;  # FordPrefHybridPowerFlowAlternate (MICI only)
  bmsLowerRightDisplay @29 :UInt8;  # mici_complication: 0=off..4=time to lead (MICI only)
  bmsRainbowMode @30 :Bool;  # RainbowMode -- upstream sunnypilot param, shown in BP MICI visuals
  bmsHideOnroadFade @31 :Bool;  # mici_hide_onroad_fade (MICI only)

  # --- Longitudinal Tuning ---
  bmsBypassBpLongitudinalControl @32 :Bool;  # disable_BP_long_UI
  bmsDisableDownhillCompensation @33 :Bool;  # disable_downhill_comp_UI
  bmsRemovedSpare34 @34 :Bool;  # removed: Ford radar toggle (#240)

  # --- Lateral Tuning ---
  bmsDisableBpLateralControl @35 :Bool;  # disable_BP_lat_UI
  bmsPrimaryControlVariable @36 :UInt8;  # FordPrefLateralControl: 0=curvature, 1=angle
  bmsDisableLaneChangeUnderSpeed @37 :Bool;  # BlinkerPauseLaneChange
  bmsMinimumSpeedToPauseLaneChange @38 :UInt8;  # BlinkerMinLateralControlSpeed
  bmsShowLateralControlMode @39 :Bool;  # BpShowLateralControl

  # --- Angle Tuning (angle-mode-only menu items) ---
  bmsLowSpeedAdjustmentFactor @40 :Float32;  # FordLowSpeedFactor_ang
  bmsHighSpeedAdjustmentFactor @41 :Float32;  # FordHighSpeedFactor_ang
  bmsLaneChangeFactorHighAngle @42 :Float32;  # lane_change_factor_high_ang
  bmsEnableLanefullModeAngle @55 :Bool;  # enable_lane_full_mode_ang (the saved setting; Blendful forces it off at runtime)

  # --- Curvature Tuning (curvature-mode-only menu items) ---
  bmsEnableHumanTurnDetection @43 :Bool;  # enable_human_turn_detection_curv
  bmsLaneChangeFactorHighCurvature @44 :Float32;  # lane_change_factor_high_curv
  bmsEnableLanePositioning @45 :Bool;  # enable_lane_positioning_curv
  bmsInLaneOffset @46 :Float32;  # custom_path_offset_curv
  bmsEnableLanefullMode @47 :Bool;  # enable_lane_full_mode_curv
  bmsUseCustomTuningProfile @48 :Bool;  # custom_profile_curv
  bmsPredictedCurvatureBlendRatioHigh @49 :Float32;  # pc_blend_ratio_high_C_UI_curv
  bmsPredictedCurvatureBlendRatioLow @50 :Float32;  # pc_blend_ratio_low_C_UI_curv
  bmsCenteringPidGain @51 :Float32;  # LC_PID_gain_UI_curv

  # --- Fingerprint (not a menu item, but requested alongside the settings snapshot) ---
  bmsFingerprintForced @52 :Bool;  # true when CarParams.fingerprintSource == fixed (CarPlatformBundle / FINGERPRINT env)
  bmsFingerprint @53 :Text;  # CarParams.carFingerprint

  # BluePilot: lateral mode the car controller actually ran this frame (not the param).
  # Only published by Ford BP, so other cars show nothing.
  activeLateralMode @54 :LateralMode;

  enum LateralMode {
    openpilot @0;  # BP lateral bypassed (disable_BP_lat_UI)
    curvature @1;
    angle @2;      # BluePilot's own lateral in angle mode
    database @3;   # firmware control ("Database Tuning"): the steering module's own numbers
  }

  # BluePilot: the Ford lateral controller's status, one field per field of
  # opendbc/bluepilot_lateral/host_types.py LateralStatus (same names, same meaning). The six
  # diagnostics at @0-@5 are BluePilot's own lateral's (host_types.ClassicStatus), written while it steers.
  lateral @56 :Lateral;

  struct Lateral {
    active @0 :Bool;                 # BluePilot's controller ran (false: openpilot's stock Ford command)
    supportLevel @1 :UInt8;          # 0 fallback, 1 curvature, 2 full, 3 not supported (dashcam only)
    supportReason @2 :Text;
    strategy @3 :Text;               # the steering module's part numbers as read this start; "" = no answer
    dataFile @4 :Text;
    calibration @5 :Text;
    requestState @6 :UInt8;          # 0 off, 1 requesting, 2 active, 3 waiting for the module, 4 waiting for the panda, 5 denied, 6 driver's own turn (reset)
    pscmState @7 :Int8;              # LatCtlSte_D_Stat; -1 on a car that doesn't report it
    pscmLimit @8 :Int8;              # LatCtlLim_D_Stat
    pscmCapability @9 :Int8;         # LatCtlCpblty_D_Stat
    requestedCurvature @10 :Float32;
    commandedCurvature @11 :Float32;
    curvature @12 :Float32;
    pathAngle @13 :Float32;
    measuredCurvature @14 :Float32;
    limited @15 :Bool;
    lateralAccelLimit @16 :Float32;
    degraded @17 :Bool;
    degradedReason @18 :Text;
    # the health check's gain windows and sensor zeros, no longer computed: never written, so never renumbered or reused
    curvatureGainDEPRECATED @19 :Float32;
    limitedShareDEPRECATED @20 :Float32;
    pandaTxBlockedDEPRECATED @21 :UInt32;
    standstillYawRateDEPRECATED @22 :Float32;
    standstillSteeringTorqueDEPRECATED @23 :Float32;
    laneMessage @24 :Text;           # the lane-message variant the frames are built by
    lag @25 :Float32;                # the table row's lag at this speed, s; 0 where it has none
    pathAngleEnabled @26 :Bool;      # path angle is switched on for this module's table row, and the panda was told
    pscmLimitAlert @27 :Bool;        # the module reported its torque limit reached for the dwell: selfdrived's steerSaturated
    controller @28 :UInt8;           # who steers (host_types.LateralController): 0 stock, 1 BluePilot's own lateral, 2 firmware control
  }
}

struct CarStateBP @0xb057204d7deadf3f {
  hybridDrive @0 :HybridDrive;
  hybridBattery @1 :HybridBattery;
  brakeLightStatus @2 :BrakeLightStatus;
  gps @3 :Gps;
  parkAid @4 :ParkAid;
  longitudinal @5 :Longitudinal;
  illumination @6 :Illumination;

  # Ford APIM GPS; ubloxd's fallback when the u-blox has no fix
  struct Gps {
    hasFix @0 :Bool;
    frameMonoTime @1 :UInt64;         # ns, Nav_1 receive time; 0 = never
    latitude @2 :Float64;             # deg
    longitude @3 :Float64;            # deg
    altitude @4 :Float32;             # m MSL
    speed @5 :Float32;                # m/s
    bearingDeg @6 :Float32;
    vNED @7 :List(Float32);           # m/s
    horizontalAccuracy @8 :Float32;   # m
    verticalAccuracy @9 :Float32;     # m
    speedAccuracy @10 :Float32;       # m/s
    bearingAccuracyDeg @11 :Float32;
    unixTimestampMillis @12 :Int64;
    satelliteCount @13 :UInt8;        # 0 = unknown
  }

  struct HybridDrive {
    dataAvailable @0 :Bool;
    throttleDemandPercent @1 :Float32;
    throttleThresholdPercent @2 :Float32;
    powerFlowMode @3 :Text;
    powerFlowModeValue @5 :UInt8;  # Raw numeric value for PlotJuggler compatibility
    engineOnReason @4 :Text;
    engineOnReasonValue @6 :UInt8;  # Raw numeric value for PlotJuggler compatibility
  }

  struct HybridBattery {
    dataAvailable @0 :Bool;
    voltHighLimit @1 :Float32;
    voltLowLimit @2 :Float32;
    voltActual @3 :Float32;
    ampsActual @4 :Float32;  # from MtrTracData_1_FD1; Battery_Traction_1 carries no current on Mach-E
    socMinPerc @5 :Float32;
    socMaxPerc @6 :Float32;
    socActual @7 :Float32;
    packTempC @8 :Float32;  # BattTrac_Te_Actl (0x24C)
    coolantTempC @9 :Float32;  # BattTracClnt_Te_Actl (0x24B): battery coolant; above the pack = heating it, below = cooling it
    thermalDataAvailable @10 :Bool;  # false on a sensor fault/unknown code or without battery data
  }

  struct BrakeLightStatus {
    dataAvailable @0 :Bool;
    brakeLightsOn @1 :Bool;
  }

  # Ford park aid (camera bus ParkAid_Aud_Warn_Stat/Stat2). Each zone is a step, not a distance: 15 clear,
  # lower closer, 0 off. Zones run left to right as seen from the driver's seat: corner, center, center, corner.
  struct ParkAid {
    dataAvailable @0 :Bool;     # both park aid frames arrived in the last second
    frontStatus @1 :UInt8;      # the module's: 0 disabled, 1 enabled, 3 faulted
    rearStatus @2 :UInt8;
    frontZones @3 :List(UInt8);
    rearZones @4 :List(UInt8);
    frontChime @5 :UInt8;       # the chime step the module asks for, 0 none
    rearChime @6 :UInt8;
    fault @7 :UInt8;            # PrkAid_D_Falt: 0 no fault
  }

  # Ford body module interior lighting (BodyInfo_3_FD1); the comma's screen follows it at night
  struct Illumination {
    dataAvailable @0 :Bool;
    dimmingLevel @1 :UInt8;     # Dimming_Lvl: 1-12 Night_1..12 (the dimmer setting), 13-18 Day_1..6, 0 off, 254/255 unknown
    dayNight @2 :UInt8;         # Day_Night_Status: 1 day, 2 night, 0 null
    ambientLight @3 :UInt8;     # Litval: 0 night, 1-4 twilight, 5 day
  }

  # BluePilot: for the onroad braking indicator
  struct Longitudinal {
    frictionBrake @0 :Bool;
    regenDecel @1 :Float32;  # m/s^2, 0 when not regen braking
  }
}

# BluePilot: in-lane nudge from radard_bp. Claims the CustomReserved15 struct id. Offsets are left-positive meters.
struct LaneNudgeBP @0xbd443b539493bc68 {
  enabled @0 :Bool;        # false: the rest is a shadow computation, nothing steers
  offset @1 :Float32;      # rate-limited; what Blendful uses
  target @2 :Float32;      # before the rate limit
  threatSide @3 :UInt8;    # 0 none, 1 vehicle on the left (we move right), 2 on the right (we move left)
  state @4 :UInt8;         # 0 idle, 1 nudging (radar), 2 holding (blind-spot flag), 3 blocked (other side occupied)
  gate @5 :UInt8;          # 0 ok, 1 speed, 2 lat inactive, 3 lane change, 4 blinker, 5 driver, 6 lines, 7 curve, 8 no model, 9 radar (side not known, Reverse, frozen)
  gapLeft @6 :Float32;     # m, the vehicle's clearance to the car, as the gap to our line it is in a 3.6 m lane (99 = none)
  gapRight @7 :Float32;
  largeLeft @8 :Bool;
  largeRight @9 :Bool;
  room @10 :Float32;       # m free on the far side
  # BluePilot lane change gap check: the nearest moving vehicle ahead in each next lane (99 = none), and its speed
  # relative to the car (m/s, + pulling away)
  aheadLeft @11 :Float32;
  aheadLeftV @12 :Float32;
  aheadRight @13 :Float32;
  aheadRightV @14 :Float32;
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

# BluePilot: a DC fast-charge session on an F-150 Lightning, for the charge screen (claims the CustomReserved18 slot).
# bluepilot/selfdrive/dc_charge/dc_charged.py sends it once a second while a session runs, and once with active false
# when it ends. Bus 0 values, and with comma power the values of its last poll of the charge module over the OBD-II
# port. holdOffroad: an OBD session runs; hardwared keeps the device offroad and pandad keeps the OBD-II port on while
# this message is alive with it set, so a process that dies releases the device within 10 s.
# NaN: not read (yet). Temperatures C, power kW, energy kWh, current A, voltage V.
struct DcChargeBP @0xc86a3d38d13eb3ef {
  active @0 :Bool;
  holdOffroad @1 :Bool;
  obd @2 :Bool;                    # the OBD-II port answered: pins, station and truck limits, heater
  elapsedS @3 :Float32;            # since the session started
  pollAgeS @4 :Float32;            # since the last poll
  dcStatus @5 :Text;               # CHARGING, or the charge module's / the display's other states
  limit @6 :Limit;                 # what limits the power now
  history @7 :List(Point);         # the power since plug-in

  # bus 0, or the OBD-II port when it answers
  powerKw @8 :Float32;             # into the pack
  socDisplayed @9 :Float32;        # %
  energyKwh @10 :Float32;          # left in the pack
  packVoltage @11 :Float32;
  packCurrent @12 :Float32;        # negative while charging
  packTempMin @13 :Float32;
  packTempMax @14 :Float32;
  # bus 0 only
  cellMvMin @15 :Float32;
  cellMvMax @16 :Float32;
  coolantTemp @17 :Float32;
  # OBD-II port only
  packTempAvg @18 :Float32;
  currentRequested @19 :Float32;   # what the truck asks the station for
  truckMaxCurrent @20 :Float32;
  powerLimitKw @21 :Float32;       # what the pack takes now
  stationMaxCurrent @22 :Float32;
  stationMaxVoltage @23 :Float32;
  chargerOutputPercent @24 :Float32;   # below 100: reduced for temperature
  pinTemp1 @25 :Float32;           # DC coupler (charge port pin) temperatures
  pinTemp3 @26 :Float32;
  coolantInletTemp @27 :Float32;
  heaterKw @28 :Float32;           # coolant heater
  # this session
  powerKwMax @29 :Float32;
  powerKwAvg @30 :Float32;         # time-weighted from the first point above 5 kW
  socStart @31 :Float32;
  packTempMaxSession @32 :Float32;
  energyAddedKwh @33 :Float32;
  etaTargetPercent @34 :Float32;   # the time-to estimate: to this displayed SOC
  etaMinutes @35 :Float32;

  struct Point {
    t @0 :Float32;                 # s since the session started
    powerKw @1 :Float32;
    limit @2 :Limit;
  }

  enum Limit {
    unknown @0;    # no current yet, or no request read (CAN mode)
    full @1;       # the truck asks for its full current
    station @2;    # the station gives less than the truck asks
    pins @3;       # charge port pins at their limit
    packHot @4;
    packCold @5;
    socCurve @6;   # the truck's request falls with the SOC
  }
}

# BluePilot: the roads that leave yours ahead, from mapd's downloaded map tiles, for the comma 3X scenic road
# (claims the CustomReserved19 slot). bluepilot/selfdrive/map_ahead/map_aheadd.py fills it, only while the scenic
# road and its map roads setting are on
struct MapAheadBP @0xa4f1eb3323f5f582 {
  status @0 :Status;
  roadLanes @1 :UInt8;         # the lane count tagged on your road; 0: not tagged
  roadOneWay @2 :Bool;
  matchOffset @3 :Float32;     # m from the GPS fix to your road's centerline
  sideRoads @4 :List(SideRoad);  # nearest first
  # your road's center line ahead, as the side roads follow it (to LOOK_AHEAD, onto the straightest road where it
  # ends): points in m along and to the right of your road's heading where you are, from the matched point (0, 0)
  aheadAlong @5 :List(Float32);
  aheadRight @6 :List(Float32);

  enum Status {
    noMaps @0;    # no downloaded maps on the device
    noFix @1;     # no GPS fix
    noTile @2;    # no map tile for where you are, or it could not be read
    noRoad @3;    # no mapped road that runs the way you are going
    matched @4;
  }

  struct SideRoad {
    distance @0 :Float32;   # m ahead along your road, as of the fix
    angleDeg @1 :Float32;   # from your heading there, positive to the right
    lanes @2 :UInt8;        # 0: not tagged
    oneWay @3 :Bool;
    named @4 :Bool;
    ramp @5 :Bool;          # looks like a ramp: one-way, unnamed, leaving at a shallow angle (the map has no road types)
    id @6 :UInt32;          # this road: its first node past the junction, stable while the same tile is loaded
    # its shape from the junction: points in m along and to the right of your heading there, starting at 0, 0
    shapeAlong @7 :List(Float32);
    shapeRight @8 :List(Float32);
    # the roundabout where your road ahead ends (the end of aheadAlong/aheadRight), or a road off it: listed at that
    # distance, its shape starting where it leaves the ring
    roundabout @9 :Bool;
  }
}
