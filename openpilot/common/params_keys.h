#pragma once

#include <string>
#include <unordered_map>

#include "openpilot/cereal/gen/cpp/log.capnp.h"

inline static std::unordered_map<std::string, ParamKeyAttributes> keys = {
    {"AccessToken", {CLEAR_ON_MANAGER_START | DONT_LOG, STRING}},
    {"AdbEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDM", {PERSISTENT | BACKUP, BOOL}},
    {"AlwaysOnDMLock", {PERSISTENT, BOOL}},
    {"ApiCache_FirehoseStats", {PERSISTENT, JSON}},
    {"AssistNowToken", {PERSISTENT, STRING}},
    {"AthenadPid", {PERSISTENT, INT}},
    {"AthenadUploadQueue", {PERSISTENT, JSON}},
    {"AthenadRecentlyViewedRoutes", {PERSISTENT, STRING}},
    {"BootCount", {PERSISTENT, INT}},
    {"CalibrationParams", {PERSISTENT, BYTES}},
    {"CameraDebugExpGain", {CLEAR_ON_MANAGER_START, STRING}},
    {"CameraDebugExpTime", {CLEAR_ON_MANAGER_START, STRING}},
    {"CarBatteryCapacity", {PERSISTENT, INT}},
    {"CarParams", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsPersistent", {PERSISTENT, BYTES}},
    {"CarParamsPrevRoute", {PERSISTENT, BYTES}},
    {"CompletedTrainingVersion", {PERSISTENT, STRING, "0"}},
    {"ControlsReady", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"CurrentBootlog", {PERSISTENT, STRING}},
    {"CurrentRoute", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"DisableDriverCameraIR", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisableLogging", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"DisablePowerDown", {PERSISTENT | BACKUP, BOOL}},
    {"DisableUpdates", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DisengageOnAccelerator", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"DongleId", {PERSISTENT, STRING}},
    {"DoReboot", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoShutdown", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DoUninstall", {CLEAR_ON_MANAGER_START, BOOL}},
    {"DriverTooDistracted", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"DriverLockoutCount", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, INT, "0"}},
    {"AlphaLongitudinalEnabled", {PERSISTENT | DEVELOPMENT_ONLY | BACKUP, BOOL}},
    {"FirmwareQueryDone", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ForcePowerDown", {PERSISTENT, BOOL}},
    {"GitBranch", {PERSISTENT, STRING}},
    {"GitCommit", {PERSISTENT, STRING}},
    {"GitCommitDate", {PERSISTENT, STRING}},
    {"GitDiff", {PERSISTENT, STRING}},
    {"GithubSshKeys", {PERSISTENT | BACKUP, STRING}},
    {"GithubUsername", {PERSISTENT | BACKUP, STRING}},
    {"GitRemote", {PERSISTENT, STRING}},
    {"GsmApn", {PERSISTENT | BACKUP, STRING}},
    {"GsmMetered", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"GsmRoaming", {PERSISTENT | BACKUP, BOOL}},
    {"HardwareSerial", {PERSISTENT, STRING}},
    {"HasAcceptedTerms", {PERSISTENT, STRING, "0"}},
    {"InstallDate", {PERSISTENT, TIME}},
    {"IsDriverViewEnabled", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsEngaged", {PERSISTENT, BOOL}},
    {"IsLdwEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"IsLiveStreaming", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"IsMetric", {PERSISTENT | BACKUP, BOOL}},
    {"IsOffroad", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsRhdDetected", {PERSISTENT, BOOL}},
    {"IsReleaseBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsTestedBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"JoystickDebugMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LanguageSetting", {PERSISTENT | BACKUP, STRING, "en"}},
    {"LastAthenaPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"LastGPSPosition", {PERSISTENT, BYTES}},
    {"LastManagerExitReason", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastOffroadStatusPacket", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"LastAgnosPowerMonitorShutdown", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastPowerDropDetected", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateException", {CLEAR_ON_MANAGER_START, STRING}},
    {"LastUpdateRouteCount", {PERSISTENT, INT, "0"}},
    {"LastUpdateTime", {PERSISTENT, TIME}},
    {"LastUpdateUptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"LiveDelay", {PERSISTENT | BACKUP, BYTES}},
    {"LiveParameters", {PERSISTENT, JSON}},
    {"LiveParametersV2", {PERSISTENT, BYTES}},
    {"LivestreamEncoderBitrate", {CLEAR_ON_MANAGER_START | DONT_LOG, INT}},
    {"LivestreamRequestKeyframe", {CLEAR_ON_MANAGER_START | DONT_LOG, BOOL}},
    {"LiveTorqueParameters", {PERSISTENT | DONT_LOG, BYTES}},
    {"LocationFilterInitialState", {PERSISTENT, BYTES}},
    {"LateralManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalManeuverMode", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"LongitudinalPersonality", {PERSISTENT | BACKUP, INT, std::to_string(static_cast<int>(cereal::LongitudinalPersonality::STANDARD))}},
    {"NetworkMetered", {PERSISTENT | BACKUP, BOOL}},
    {"ObdMultiplexingChanged", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"ObdMultiplexingEnabled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"Offroad_CarUnrecognized", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutBranch", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutNotDetected", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutOverheated", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutPcieUnavailable", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ChestnutUncompiled", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUpdateFailed", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ChestnutUsbSlow", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_ConnectivityNeeded", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ConnectivityNeededPrompt", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_ExcessiveActuation", {PERSISTENT, JSON}},
    {"Offroad_Recalibration", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_StorageMissing", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_TemperatureTooHigh", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UnregisteredHardware", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UpdateFailed", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_DriverMonitoringUncertain", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"OnroadCycleRequested", {CLEAR_ON_MANAGER_START, BOOL}},
    {"OpenpilotEnabledToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"PandaHeartbeatLost", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"PrimeType", {PERSISTENT, INT}},
    {"RecordAudio", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFront", {PERSISTENT | BACKUP, BOOL}},
    {"RecordFrontLock", {PERSISTENT, BOOL}},  // for the internal fleet
    {"SecOCKey", {PERSISTENT | DONT_LOG | BACKUP, STRING}},
    {"Notifications", {PERSISTENT, JSON}},
    {"ShowDebugInfo", {PERSISTENT, BOOL}},
    {"RouteCount", {PERSISTENT, INT, "0"}},
    {"SnoozeUpdate", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL}},
    {"SshEnabled", {PERSISTENT | BACKUP, BOOL}},
    {"TermsVersion", {PERSISTENT, STRING}},
    {"TorqueBar", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrainingVersion", {PERSISTENT, STRING}},
    {"UbloxAvailable", {PERSISTENT, BOOL}},
    {"UpdateAvailable", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"UpdateFailedCount", {CLEAR_ON_MANAGER_START, INT}},
    {"UpdaterAvailableBranches", {PERSISTENT, STRING}},
    {"UpdaterCurrentDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterCurrentReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterFetchAvailable", {CLEAR_ON_MANAGER_START, BOOL}},
    {"UpdaterNewDescription", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterNewReleaseNotes", {CLEAR_ON_MANAGER_START, BYTES}},
    {"UpdaterState", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterTargetBranch", {CLEAR_ON_MANAGER_START, STRING}},
    {"UpdaterLastFetchTime", {PERSISTENT, TIME}},
    {"UptimeOffroad", {PERSISTENT, FLOAT, "0.0"}},
    {"UptimeOnroad", {PERSISTENT, FLOAT, "0.0"}},
    {"ChestnutActive", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutLoading", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_IGNITION_ON, BOOL}},
    {"ChestnutRetry", {CLEAR_ON_MANAGER_START | CLEAR_ON_IGNITION_ON, BOOL}},
    {"InitialCruiseSpeedKph", {PERSISTENT, INT, "40"}},
    {"NavDestination", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, JSON}},
    {"NavigationEnabled", {PERSISTENT, BOOL, "0"}},
    {"Offroad_ChestnutModelError", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_Pairing", {CLEAR_ON_MANAGER_START, JSON}},
    {"Offroad_UploadsIgnored", {CLEAR_ON_MANAGER_START, JSON}},
    {"PairingEmail", {PERSISTENT, STRING}},
    {"PairingProvider", {PERSISTENT, STRING}},
    {"Version", {PERSISTENT, STRING}},

    // --- sunnypilot params --- //
    {"ApiCache_DriveStats", {PERSISTENT, JSON}},
    {"AutoLaneChangeBsmDelay", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AutoLaneChangeTimer", {PERSISTENT | BACKUP, INT, "0"}},
    {"BlinkerLateralReengageDelay", {PERSISTENT | BACKUP, INT, "0"}},  // seconds
    {"BlinkerMinLateralControlSpeed", {PERSISTENT | BACKUP, INT, "20"}},  // MPH or km/h
    {"BlinkerPauseLateralControl", {PERSISTENT | BACKUP, INT, "0"}},
    {"BluetoothAllowed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BluetoothEnabled", {PERSISTENT, BOOL, "0"}},
    {"Brightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"CarList", {PERSISTENT, JSON}},
    {"CarParamsSP", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BYTES}},
    {"CarParamsSPCache", {CLEAR_ON_MANAGER_START, BYTES}},
    {"CarParamsSPPersistent", {PERSISTENT, BYTES}},
    {"CarPlatformBundle", {PERSISTENT | BACKUP, JSON}},
    {"ChevronInfo", {PERSISTENT | BACKUP, INT, "4"}},
    {"CompletedSunnylinkConsentVersion", {PERSISTENT, STRING, "0"}},
    {"CompletedTrainingVersionSP", {PERSISTENT, STRING, "0"}},
    {"CustomAccIncrementsEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"CustomAccLongPressIncrement", {PERSISTENT | BACKUP, INT, "5"}},
    {"CustomAccShortPressIncrement", {PERSISTENT | BACKUP, INT, "1"}},
    {"DeviceBootMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"DevUIInfo", {PERSISTENT | BACKUP, INT, "0"}},
    {"EnableCopyparty", {PERSISTENT | BACKUP, BOOL}},
    {"EnableGithubRunner", {PERSISTENT | BACKUP, BOOL}},
    {"GreenLightAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"HasAcceptedTermsSP", {PERSISTENT, STRING, "0"}},
    {"HideVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"IntelligentCruiseButtonManagement", {PERSISTENT | BACKUP , BOOL}},
    {"InteractivityTimeout", {PERSISTENT | BACKUP, INT, "0"}},
    {"IsDevelopmentBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"IsReleaseSpBranch", {CLEAR_ON_MANAGER_START, BOOL}},
    {"LastGPSPositionFused", {PERSISTENT, STRING}},
    {"LeadDepartAlert", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"MaxTimeOffroad", {PERSISTENT | BACKUP, INT, "1800"}},
    {"ModelRunnerTypeCache", {CLEAR_ON_ONROAD_TRANSITION, INT}},
    {"OffroadMode", {CLEAR_ON_MANAGER_START, BOOL}},
    {"OnroadScreenOffBrightness", {PERSISTENT | BACKUP, INT, "0"}},
    {"OnroadScreenOffBrightnessMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadScreenOffTimer", {PERSISTENT | BACKUP, INT, "15"}},
    {"OnroadScreenOffTimerMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"OnroadUploads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"QuickBootToggle", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"QuietMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RainbowMode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RoadEdgeLaneChangeEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"RocketFuel", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ScreenSaverEnabled", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"ScreenSaverTimeout", {PERSISTENT | BACKUP, INT, "300"}},
    {"ShowAdvancedControls", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ShowTurnSignals", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"StandstillTimer", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TrueVEgoUI", {PERSISTENT | BACKUP, BOOL, "0"}},

    // MADS params
    {"Mads", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsMainCruiseAllowed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"MadsSteeringMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"MadsUnifiedEngagementMode", {PERSISTENT | BACKUP, BOOL, "1"}},

    // Model Manager params
    {"ModelManager_ActiveBundle", {PERSISTENT, JSON}},
    {"ModelManager_ActiveBundleUSBGPU", {PERSISTENT, JSON}}, //TODO-SP: kept for migration, remove on next sync?
    {"ModelManager_ActiveBundleChestnut", {PERSISTENT, JSON}},
    {"ModelManager_ActiveJson", {CLEAR_ON_MANAGER_START, JSON}},
    {"ModelManager_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"ModelManager_DownloadRef", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"ModelManager_Favs", {PERSISTENT | BACKUP, STRING}},
    {"ModelManager_LastSyncTime", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_LastSyncTime_Chestnut", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, INT, "0"}},
    {"ModelManager_ModelsCache", {PERSISTENT | BACKUP, JSON}},
    {"ModelManager_ModelsCache_Chestnut", {PERSISTENT | BACKUP, JSON}},

    // Neural Network Lateral Control
    {"NeuralNetworkLateralControl", {PERSISTENT | BACKUP, BOOL, "0"}},

    // sunnylink params
    {"EnableSunnylinkUploader", {PERSISTENT | BACKUP, BOOL}},
    {"LastSunnylinkPingTime", {CLEAR_ON_MANAGER_START, INT}},
    {"ParamsVersion", {PERSISTENT, INT}},
    {"SunnylinkCache_Roles", {PERSISTENT, STRING}},
    {"SunnylinkCache_Users", {PERSISTENT, STRING}},
    {"SunnylinkDongleId", {PERSISTENT, STRING}},
    {"SunnylinkdPid", {PERSISTENT, INT}},
    {"SunnylinkEnabled", {PERSISTENT, BOOL, "1"}},
    {"SunnylinkLocalConnectPhoneRequest", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkLocalConnectPhoneWindow", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkLocalBleGrants", {PERSISTENT | DONT_LOG, JSON}},
    {"SunnylinkLocalBleKey", {PERSISTENT | DONT_LOG, BYTES}},
    {"SunnylinkLocalBluetoothStatus", {CLEAR_ON_MANAGER_START | DONT_LOG, JSON}},
    {"SunnylinkTempFault", {CLEAR_ON_MANAGER_START | CLEAR_ON_OFFROAD_TRANSITION, BOOL, "0"}},

    // Backup Manager params
    {"BackupManager_CreateBackup", {PERSISTENT, BOOL}},
    {"BackupManager_RestoreVersion", {PERSISTENT, STRING}},

    // sunnypilot car specific params
    {"HyundaiLongitudinalTuning", {PERSISTENT | BACKUP, INT, "0"}},
    {"SubaruStopAndGo", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SubaruStopAndGoManualParkingBrake", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaCoopSteering", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TeslaMadsScreenButton", {PERSISTENT | BACKUP, INT, "0"}},
    {"ToyotaEnhancedBsm", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaEnforceStockLongitudinal", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaStopAndGoHack", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ToyotaTSS2Smooth", {PERSISTENT | BACKUP, BOOL, "0"}},

    {"BlindSpot", {PERSISTENT | BACKUP, BOOL, "0"}},

    // sunnypilot model params
    {"CameraOffset", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"LagdToggle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"LagdToggleDelay", {PERSISTENT | BACKUP, FLOAT, "0.2"}},
    {"LagdValueCache", {PERSISTENT, FLOAT, "0.2"}},
    {"LaneTurnDesire", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LaneTurnValue", {PERSISTENT | BACKUP, FLOAT, "19.0"}},
    {"Blendful", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"PlanplusControl", {PERSISTENT | BACKUP, FLOAT, "1.0"}},

    // mapd
    {"MapAdvisorySpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT}},
    {"Mapd_ClearCache", {CLEAR_ON_MANAGER_START, BOOL}},
    {"MapdVersion", {PERSISTENT, STRING}},
    {"MapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, FLOAT, "0.0"}},
    {"NextMapSpeedLimit", {CLEAR_ON_ONROAD_TRANSITION, JSON}},
    {"Offroad_OSMUpdateRequired", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmDbUpdatesCheck", {CLEAR_ON_MANAGER_START, BOOL}},  // mapd database update happens with device ON, reset on boot
    {"OSMDownloadBounds", {PERSISTENT, STRING}},
    {"OsmDownloadedDate", {PERSISTENT, STRING, "0.0"}},
    {"OSMDownloadLocations", {PERSISTENT, JSON}},
    {"OSMDownloadProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"OsmLocal", {PERSISTENT, BOOL}},
    {"OsmLocationName", {PERSISTENT, STRING}},
    {"OsmLocationTitle", {PERSISTENT, STRING}},
    {"OsmLocationUrl", {PERSISTENT, STRING}},
    {"OsmStateName", {PERSISTENT, STRING, "All"}},
    {"OsmStateTitle", {PERSISTENT, STRING}},
    {"OsmWayTest", {PERSISTENT, STRING}},
    {"RoadName", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"RoadNameToggle", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Speed Limit
    {"SpeedLimitMode", {PERSISTENT | BACKUP, INT, "1"}},
    {"SpeedLimitOffsetType", {PERSISTENT | BACKUP, INT, "0"}},
    {"SpeedLimitPolicy", {PERSISTENT | BACKUP, INT, "3"}},
    {"SpeedLimitValueOffset", {PERSISTENT | BACKUP, INT, "0"}},

    // Smart Cruise Control
    {"MapTargetVelocities", {CLEAR_ON_ONROAD_TRANSITION, STRING}},
    {"SmartCruiseControlMap", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"SmartCruiseControlVision", {PERSISTENT | BACKUP, BOOL, "0"}},

    // Torque lateral control custom params
    {"CustomTorqueParams", {PERSISTENT | BACKUP , BOOL}},
    {"EnforceTorqueControl", {PERSISTENT | BACKUP, BOOL}},
    {"LateralJerkTorqueController", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"LiveTorqueParamsToggle", {PERSISTENT | BACKUP , BOOL}},
    {"LiveTorqueParamsRelaxedToggle", {PERSISTENT | BACKUP , BOOL}},
    {"TorqueControlTune", {PERSISTENT | BACKUP, FLOAT}},
    {"TorqueControlTuneMigrated", {PERSISTENT | BACKUP, STRING, "0.0"}},
    {"TorqueParamsOverrideEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"TorqueParamsOverrideFriction", {PERSISTENT | BACKUP, FLOAT, "0.1"}},
    {"TorqueParamsOverrideLatAccelFactor", {PERSISTENT | BACKUP, FLOAT, "2.5"}},

    // BluePilot Ford lateral control: the lines `python -m opendbc.bluepilot_lateral.params.manifest` prints
    // (test_lateral_params.py checks them)
    {"FordPrefLateralControl", {PERSISTENT | BACKUP, INT, "0"}},
    {"FordPrefSteerAngleCurvature", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"disable_BP_lat_UI", {PERSISTENT | BACKUP, BOOL, "0"}},
    // BluePilot: firmware control (the steering module's own numbers, where its software has a row), off by default
    {"FordPrefFirmwareLateral", {PERSISTENT | BACKUP, BOOL, "1"}},
    // curvature-primary mode
    {"enable_human_turn_detection_curv", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"lane_change_factor_high_curv", {PERSISTENT | BACKUP, FLOAT, "0.85"}},
    {"pc_blend_ratio_high_C_UI_curv", {PERSISTENT | BACKUP, FLOAT, "0.4"}},
    {"pc_blend_ratio_low_C_UI_curv", {PERSISTENT | BACKUP, FLOAT, "0.4"}},
    {"enable_lane_positioning_curv", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"custom_path_offset_curv", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"enable_lane_full_mode_curv", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"custom_profile_curv", {PERSISTENT | BACKUP, INT, "0"}},
    {"LC_PID_gain_UI_curv", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    // angle-primary mode
    {"FordLowSpeedFactor_ang", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"FordHighSpeedFactor_ang", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"FordHighSpeedDampening_ang", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"lane_change_factor_high_ang", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"enable_lane_positioning_ang", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"enable_lane_full_mode_ang", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"custom_path_offset_ang", {PERSISTENT | BACKUP, FLOAT, "0.0"}},
    {"lane_centering_strength_ang", {PERSISTENT | BACKUP, FLOAT, "0.25"}},

    // BluePilot Ford lateral: firmware control steered this car at its last start (ford_lateral_support.py): the settings pages and
    // sunnylink grey the lateral tuning out with it. Not backed up: it describes one car
    {"FordLateralFirmwareActive", {PERSISTENT, BOOL, "0"}},
    // how this Ford was steered at its last start, and the steering module's part numbers then
    // (bluepilot/selfdrive/car/ford_lateral_support.py). Not backed up: it describes one car.
    {"FordLateralSupport", {PERSISTENT, JSON}},
    {"Offroad_FordLateralSupport", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, JSON}},

    // BluePilot: a manager process the paired Companion asked to restart while offroad (bluepilot/system/manager/companion_restart.py)
    {"BPCompanionRestartProcess", {CLEAR_ON_MANAGER_START, STRING}},
    // BluePilot: manager processes the paired Companion stopped while offroad, comma-separated, until the next drive
    // (bluepilot/system/manager/companion_restart.py)
    {"BPCompanionStoppedProcesses", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, STRING}},
    // BluePilot: the paired Companion holds the parked comma out of power save until the next drive
    // (bluepilot/system/hardware/companion_power.py)
    {"BPCompanionFullPower", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    // BluePilot: the Companion page has been shown once at boot (openpilot/selfdrive/ui/bp/widgets/companion_intro.py)
    {"BPCompanionIntroShown", {PERSISTENT, BOOL, "0"}},
    // BluePilot: the least fan speed in percent, 0 for automatic, set with the slider under the fan icon; hardwared
    // never runs the fan slower than its own controller asks (bluepilot/system/hardware/fan_speed.py)
    {"BPFanMinSpeed", {PERSISTENT, INT, "0"}},
    // BluePilot: the F-150 Lightning DC charge screen (bluepilot/selfdrive/dc_charge): 0 off (default), 1 bus 0 only,
    // 2 bus 0 and the OBD-II port (optional comma power)
    {"BPDcChargeMode", {PERSISTENT | BACKUP, INT, "0"}},

    // BluePilot (BPx): BluePilot's own settings
    {"ShowBlindspotOverlay", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"send_hands_free_cluster_msg", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPLaneChangeCluster", {PERSISTENT | BACKUP, BOOL, "1"}},
    // Ford Radar Leads: the CAN FD front radar's own detections as radar tracks in place of the camera's 0x3D7 object,
    // read at car start (opendbc sunnypilot/car/ford/bluepilot/radar_canfd.py)
    {"FordPrefCanFdRadarLeads", {PERSISTENT | BACKUP, BOOL, "0"}},
    // the lateral settings' names before the curvature / angle split (params_migration.py seeds the new ones from them)
    {"enable_human_turn_detection", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"lane_change_factor_high", {PERSISTENT | BACKUP, FLOAT, "0.85"}},
    {"pc_blend_ratio_high_C_UI", {PERSISTENT | BACKUP, FLOAT, "0.4"}},
    {"pc_blend_ratio_low_C_UI", {PERSISTENT | BACKUP, FLOAT, "0.4"}},
    {"enable_lane_positioning", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"custom_path_offset", {PERSISTENT | BACKUP, FLOAT,"0.0"}},
    {"enable_lane_full_mode", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"custom_profile", {PERSISTENT | BACKUP, INT, "0"}},
    {"LC_PID_gain_UI", {PERSISTENT | BACKUP, FLOAT, "3.0"}},
    {"FordAngleLowSpeedFactor", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"FordAngleHighSpeedFactor", {PERSISTENT | BACKUP, FLOAT, "1.0"}},
    {"BPLateralSchemeParamsMigratedV1", {PERSISTENT | BACKUP, STRING, "0"}},
    {"disable_BP_long_UI", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"disable_downhill_comp_UI", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPLongRegenBlend", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: regen coasting for op long (read at car init)
    {"vbatt_pause_charging", {PERSISTENT | BACKUP, FLOAT, "11.8"}},
    {"show_lead_speed", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"FordPrefShowRadarLeadOverlay", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPShowRadarTracks", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FordPrefRadarOverlaySize", {PERSISTENT | BACKUP, INT, "1"}},
    {"FordPrefRadarOverlayStyle", {PERSISTENT | BACKUP, INT, "0"}},  // comma 3X camera and plain views: 0=boxes under a chevron, 1=a tag beside the chevron (the rendered world's form)
    {"FordPrefHybridBatteryStatus", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FordPrefHybridPowerFlow", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FordPrefHybridDriveGaugeSize", {PERSISTENT | BACKUP, INT, "1"}},
    {"FordPrefGaugeStyle", {PERSISTENT | BACKUP, INT, "0"}},  // hybrid/EV gauge style: 0=flat, 1=arched
    {"FordPrefHevDataAvailable", {CLEAR_ON_MANAGER_START, BOOL, "0"}},
    {"FordPrefHevBattDataAvailable", {CLEAR_ON_MANAGER_START, BOOL, "0"}},
    {"mici_complication", {PERSISTENT | BACKUP, INT, "0"}},
    {"BPComplicationEngagedOnly", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"ShowBrakeStatus", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"FordPrefHybridPowerFlowAlternate", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"mici_hide_onroad_fade", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"mici_hide_onroad_border", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPHideOnroadBorder", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPViewScreenOff", {PERSISTENT | BACKUP, BOOL, "0"}},  // comma screen dark while BP view shows the drive on the phone; alerts it shows light it
    {"BPViewHideStatus", {PERSISTENT | BACKUP, BOOL, "0"}},  // comma 3X BP view screen: no driver monitor icon or status border
    {"BPViewWarningsOnly", {PERSISTENT | BACKUP, BOOL, "0"}},  // comma 3X BP view screen: warnings and critical alerts, and driver monitoring's
    {"BPViewMeteredWifi", {PERSISTENT | BACKUP, BOOL, "1"}},  // while a drive has BP view streaming, the comma's Wi-Fi is metered; put back after
    {"BPDrivingScene", {PERSISTENT | BACKUP, INT, "0"}},  // comma 3X Minimal Driving View scene: 0=plain, 1=rendered world (2, the old scenic road, reads as 1 with BPSceneScenery)
    {"BPSceneRoadMotion", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPSceneDashedLines", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPSceneLeadVehicle", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPSceneGround", {PERSISTENT | BACKUP, BOOL, "0"}},  // rendered world: grass and a gravel shoulder beside the road
    {"BPSceneScenery", {PERSISTENT | BACKUP, BOOL, "0"}},  // rendered world: grass, hills, trees and a sky that follows the sun
    {"BPSceneSky", {PERSISTENT | BACKUP, INT, "0"}},  // rendered world scenery sky: 0=auto (follows the sun), 1=day, 2=dusk, 3=night
    {"BPHideCameraView", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPSceneMapRoads", {PERSISTENT | BACKUP, BOOL, "0"}},  // rendered world: side roads from the downloaded maps (runs bp_map_ahead)
    {"BPParkSensors", {PERSISTENT | BACKUP, BOOL, "0"}},  // comma 3X: the Ford park sensor zones onroad while something is near
    {"BPLaneChangeAnimation", {PERSISTENT | BACKUP, BOOL, "0"}},  // comma 3X: highlight the lane you are changing into
    {"BPRadRacerTheme", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPThemePack", {PERSISTENT | BACKUP, STRING}},  // no default: unset reads as None, which every reader takes as "" (off); an empty default fails test_set_params_with_default_value
    {"BPThemeAutoSeasonal", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPRainbowLines", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPShowBatteryTemp", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: HV battery temperature icon with coolant heating/cooling arrow (bp/mici/onroad/battery_temp_icon.py)
    {"BPShowLiveDelayIndicator", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: onroad icon until the steering delay is calculated
    {"BPShowConfidenceBall", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPShowMadsBeam", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPAnimateSteeringWheel", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"BPShowWheelHand", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPSteeringWheelIconStyle", {PERSISTENT | BACKUP, INT}},
    {"BPDMStylingChoice", {PERSISTENT | BACKUP, INT}},
    {"BPUseCustomSounds", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPCustSoundsSelection", {PERSISTENT | BACKUP, INT, "0"}},  // 0=Comma 4, 1=Comma 3x, 2=Tesla
    {"BpShowLateralControl", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPShowSteerAtLimit", {PERSISTENT | BACKUP, BOOL, "0"}},  // the quiet "Steering at Limit" note: a Ford's steering module at its limit in a turn the car still makes (#658)
    {"BPLaneChangeBlinkerHold", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: TRON holds the blinker through openpilot's lane change; off by default
    {"BPLaneNudge", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: move over for trucks (read when radard starts; needs Blendful)
    {"BPShowLaneShift", {PERSISTENT | BACKUP, BOOL, "1"}},  // BluePilot: show Move Over for Trucks' shift onroad (laneNudgeBP)
    {"BPLaneChangeOnTap", {PERSISTENT | BACKUP, BOOL, "0"}},  // BluePilot: with the hold, a tap changes lanes once the blind spot clears
    {"BPDisableLaneLineStatusColor", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPUIDebugLog", {PERSISTENT, BOOL, "0"}},
    {"BPEgpuBadge", {PERSISTENT | BACKUP, INT, "1"}},  // onroad external GPU badge (chestnut, JetLink): 0=off, 1=always, 2=warnings only
    {"BPEgpuBadgeBar", {PERSISTENT | BACKUP, BOOL, "0"}},  // the badge's heat bar: the chestnut GPU's headroom to its limit
    {"BPEgpuBadgeStyle", {PERSISTENT | BACKUP, INT, "0"}},  // the badge's look: 0=badge, 1=icon (the eGPU logo with power, load and temperature)
    // BluePilot: register the legacy model-path color setting with core Params validation
    {"CustomModelPathColor", {PERSISTENT | BACKUP, STRING, "Stock"}},
    // End BluePilot
    {"Blindspot", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BlinkerPauseLaneChange", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPConnectBackend", {PERSISTENT | BACKUP, INT, "0"}},
    {"BPUseKonik", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"BPActiveBackend", {PERSISTENT, STRING}},
    {"BPDongleIdComma", {PERSISTENT, STRING}},
    {"BPDongleIdKonik", {PERSISTENT, STRING}},
    {"BPLastSeenVersion", {PERSISTENT, STRING}},
    {"BPCarGps", {PERSISTENT | BACKUP, BOOL, "1"}},  // BluePilot: car GPS fallback
    {"BPCabinBrightness", {PERSISTENT | BACKUP, BOOL, "1"}},  // BluePilot: at night a Ford's screen follows the dash dimmer
    {"WifiFavoriteSSID", {PERSISTENT | BACKUP, STRING}},
    {"BPUpdaterStatus", {PERSISTENT, JSON}},  // BluePilot's updater wrapper: phase, progress, last check (bluepilot/system/updated)
    {"BPUpdaterHistory", {PERSISTENT, JSON}},  // and what it did: found, downloaded, installed, failed, kept local

    // BluePilot: JetLink (jetlink_repo, zoompilot/jetlink, MIT), the big driving model on a computer on the USB-C port.
    // JetLink's canonical names (its docs/porting.md); bluepilot/jetlink_adapter reads them.
    {"JetlinkLink", {PERSISTENT | BACKUP, INT, "0"}},  // 0 off, 1 USB (Jetson, PC, Mac, Android), 2 iOS
    {"JetlinkProgress", {CLEAR_ON_MANAGER_START, JSON}},
    {"JetlinkSpec", {PERSISTENT, JSON}},  // survives reboots, or every drive rebuilds the engine for minutes
    {"JetlinkChargePhone", {PERSISTENT, BOOL, "0"}},
    {"Offroad_JetlinkUnavailable", {CLEAR_ON_MANAGER_START, JSON}},
    {"JetlinkChargeBoots", {PERSISTENT, JSON}},  // the Charge Phone guard's short-boot count (jetlink_adapter/charge_guard.py)
    {"Offroad_JetlinkChargeOff", {CLEAR_ON_MANAGER_START, JSON}},
    // End BluePilot

    // BluePilot: remote support, a temporary Tailscale session the user starts (bluepilot/system/remote_support).
    // A reboot or a drive clears the request, which ends the session.
    {"BPRemoteSupport", {CLEAR_ON_MANAGER_START | CLEAR_ON_ONROAD_TRANSITION, BOOL}},
    {"Offroad_BPRemoteSupport", {CLEAR_ON_MANAGER_START, JSON}},

    // BluePilot: Adaptive Cruise Button Management (A-ICBM)
    {"AicbmEnabled", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AicbmWasOn", {PERSISTENT | BACKUP, BOOL, "0"}},  // not a setting: tells when A-ICBM is switched on
    {"AicbmTransport", {PERSISTENT | BACKUP, INT, "1"}},
    {"AicbmLeadPrebrake", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"AicbmPrebrakeFeel", {PERSISTENT | BACKUP, INT, "1"}},
    {"AicbmAntiSurge", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"AicbmCurveFeel", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmDynamicGap", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"AicbmGapProfile", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmGapCity", {PERSISTENT | BACKUP, INT, "1"}},
    {"AicbmGapSuburban", {PERSISTENT | BACKUP, INT, "2"}},
    {"AicbmGapHighway", {PERSISTENT | BACKUP, INT, "2"}},
    {"AicbmGapRain", {PERSISTENT | BACKUP, INT, "1"}},
    {"AicbmAutoResume", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"AicbmSavedRestore", {PERSISTENT | BACKUP, BOOL, "1"}},
    {"AicbmAutospeed", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AicbmAutospeedOffset", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmAutospeedOffsetMode", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmAutospeedOffsetStreet", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmAutospeedOffsetHighway", {PERSISTENT | BACKUP, INT, "0"}},
    {"AicbmAutospeedModel", {PERSISTENT | BACKUP, BOOL, "0"}},
    {"AicbmDebug", {PERSISTENT | BACKUP, BOOL, "0"}},
    // End BluePilot

    // BluePilot: Companion remote access, the comma's own node on the owner's tailnet while parked
    // (bluepilot/system/companion_tailnet). SignOut asks it to log out and forget its state at the next park.
    {"BPCompanionTailnet", {PERSISTENT, BOOL, "0"}},
    {"BPCompanionTailnetSignOut", {PERSISTENT, BOOL, "0"}},
    // BluePilot: a phone on the tailnet may change settings, not only read them. Set on the comma's Companion page only.
    {"BPCompanionRemoteSettings", {PERSISTENT, BOOL, "0"}},
    // End BluePilot
};
