import type { DeviceSetting, SettingsCatalog, SettingValue } from './deviceSettings'
import { canRestoreInactive, formatSettingValue, namedSettingValue, settingsItems, SettingsChanged, supportsSettingValue } from './deviceSettings.ts'

const FORMAT = 'bluepilot-companion-settings'
const OLD_FORMAT = 'bluepilot-companion-display'
export const MAX_DISPLAY_BACKUP_BYTES = 32_768
export type DisplayBackup = { created: string; values: Record<string, SettingValue> }
export const MAX_SAVED_BACKUPS = 24
export type BackupEntry = { id: string; backup: DisplayBackup }
export type RecoveryEntry = { device: string | null; backup: DisplayBackup; target?: string }
export type BackupLibrary = {
  saved: BackupEntry[]
  recoveries: RecoveryEntry[]
}

function pairingId(value: unknown): value is string {
  return typeof value === 'string' && value.length > 0 && value.length <= 128
}

export function parseBackupLibrary(raw: string): BackupLibrary {
  const library: unknown = JSON.parse(raw)
  if (!record(library) || !Array.isArray(library.saved) || library.saved.length > MAX_SAVED_BACKUPS) {
    throw new Error('Could not load the backup library.')
  }
  const ids = new Set<string>()
  const saved = library.saved.map(entry => {
    if (!record(entry) || typeof entry.id !== 'string' || !entry.id || ids.has(entry.id) || typeof entry.file !== 'string') {
      throw new Error('Could not load a saved settings backup.')
    }
    ids.add(entry.id)
    return { id: entry.id, backup: parseDisplayBackup(entry.file) }
  })
  if (Array.isArray(library.recoveries)) {
    const devices = new Set<string | null>()
    const recoveries = library.recoveries.map(entry => {
      if (!record(entry) || (entry.device !== null && !pairingId(entry.device)) || devices.has(entry.device) || typeof entry.file !== 'string') {
        throw new Error('Could not load a saved recovery copy.')
      }
      devices.add(entry.device)
      const target = entry.device !== null && typeof entry.target === 'string' && ids.has(entry.target) ? entry.target : undefined
      return { device: entry.device, backup: parseDisplayBackup(entry.file), ...(target ? { target } : {}) }
    })
    return { saved, recoveries }
  }
  if (typeof library.recovery !== 'string') return { saved, recoveries: [] }
  const pending = library.interrupted
  const pendingDevice = record(pending) && pairingId(pending.device) ? pending.device : null
  const device = pairingId(library.recoveryDevice) ? library.recoveryDevice : pendingDevice
  const target = device !== null && device === pendingDevice && record(pending) &&
    typeof pending.id === 'string' && ids.has(pending.id) ? pending.id : undefined
  return { saved, recoveries: [{ device, backup: parseDisplayBackup(library.recovery), ...(target ? { target } : {}) }] }
}

export function serializeBackupLibrary(library: BackupLibrary) {
  return JSON.stringify({
    saved: library.saved.map(({ id, backup }) => ({ id, file: serializeDisplayBackup(backup) })),
    recoveries: library.recoveries.map(({ device, backup, target }) => ({ device, file: serializeDisplayBackup(backup), target })),
  })
}

function record(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object' && !Array.isArray(value)
}

// Backups before catalog revision 2 named Companion's own keys. Each maps to its param, with the change in meaning.
type Legacy = [param: string, convert?: 'invert' | 'bool']
const LEGACY_KEYS: Record<string, Legacy> = {
  onroadBorder: ['BPHideOnroadBorder', 'invert'], rainbowLines: ['BPRainbowLines'], steeringWheelAnimation: ['BPAnimateSteeringWheel'],
  seasonalTheme: ['BPThemeAutoSeasonal'], laneChangeAnimation: ['BPLaneChangeAnimation'], wheelIconStyle: ['BPSteeringWheelIconStyle'],
  minimalDrivingView: ['BPHideCameraView'], onroadFade: ['mici_hide_onroad_fade', 'invert'],
  laneStatusColor: ['BPDisableLaneLineStatusColor', 'invert'], confidenceBall: ['BPShowConfidenceBall'], steeringOnlyBeam: ['BPShowMadsBeam'],
  blindspotOverlay: ['ShowBlindspotOverlay'], brakeStatus: ['ShowBrakeStatus'], parkingSensors: ['BPParkSensors'],
  blendfulReadout: ['BPShowBlendfulReadout'], lowerRightDisplay: ['mici_complication'], lateralModeReadout: ['BpShowLateralControl'],
  steeringArc: ['TorqueBar'], standstillTimer: ['StandstillTimer'], accelerationBar: ['RocketFuel'], roadName: ['RoadNameToggle'],
  turnSignals: ['ShowTurnSignals'], leadMetrics: ['ChevronInfo'], speedometer: ['HideVEgoUI', 'invert'], trueSpeed: ['TrueVEgoUI'],
  developerDisplay: ['DevUIInfo'], themePack: ['BPThemePack'], modelPathColor: ['CustomModelPathColor'], rainbowMode: ['RainbowMode'],
  driverMonitorIcon: ['BPDMStylingChoice'], drivingScene: ['BPDrivingScene'], roadMotion: ['BPSceneRoadMotion'],
  dashedLines: ['BPSceneDashedLines'], sceneLead: ['BPSceneLeadVehicle'], scenery: ['BPSceneScenery'], sceneSky: ['BPSceneSky'],
  sceneGround: ['BPSceneGround'], sceneMapRoads: ['BPSceneMapRoads'], radarOverlay: ['FordPrefShowRadarLeadOverlay'],
  radarOverlaySize: ['FordPrefRadarOverlaySize'], radarOverlayStyle: ['FordPrefRadarOverlayStyle'], acceleratorBadge: ['BPEgpuBadge'],
  acceleratorHeat: ['BPEgpuBadgeBar'], metric: ['IsMetric', 'bool'], customSounds: ['BPUseCustomSounds'],
  soundPack: ['BPCustSoundsSelection'], hybridBattery: ['FordPrefHybridBatteryStatus'], hybridPower: ['FordPrefHybridPowerFlow'],
  hybridGaugeSize: ['FordPrefHybridDriveGaugeSize'], hybridGaugeStyle: ['FordPrefGaugeStyle'],
  hybridPowerStyle: ['FordPrefHybridPowerFlowAlternate', 'bool'], onroadBrightness: ['OnroadScreenOffBrightness'],
  onroadBrightnessDelay: ['OnroadScreenOffTimer'], settingsTimeout: ['InteractivityTimeout'], screenSaver: ['ScreenSaverEnabled'],
  screenSaverDuration: ['ScreenSaverTimeout'],
}
export const MAX_BACKUP_SETTINGS = 512

function legacyValue(value: unknown, named: boolean): value is SettingValue {
  return typeof value === 'boolean' || (typeof value === 'number' && Number.isInteger(value) && value >= 0 && value <= 65_535) || (named && namedSettingValue(value))
}

const MAX_BACKUP_TEXT = 512

function settingValue(value: unknown): value is SettingValue {
  return typeof value === 'boolean' || (typeof value === 'number' && Number.isFinite(value)) ||
    (typeof value === 'string' && value.length <= MAX_BACKUP_TEXT && !/[\x00-\x1f\x7f]/.test(value))
}

function migrate(key: string, value: SettingValue): [string, SettingValue] {
  const legacy = LEGACY_KEYS[key]
  if (!legacy) return [key, value]
  const [param, convert] = legacy
  return [param, convert === 'invert' && typeof value === 'boolean' ? !value : convert === 'bool' && typeof value === 'number' ? value !== 0 : value]
}

export function parseDisplayBackup(json: string, legacy = false): DisplayBackup {
  if (new TextEncoder().encode(json).length > MAX_DISPLAY_BACKUP_BYTES) throw new Error('Settings backup files must be 32 KB or smaller.')
  const decoded: unknown = JSON.parse(json)
  if (!record(decoded) || !record(decoded.values) || typeof decoded.created !== 'string' || !Number.isFinite(Date.parse(decoded.created))) {
    throw new Error('This file is not a BluePilot settings backup.')
  }
  const current = decoded.format === FORMAT && decoded.version === 2
  const previous = decoded.format === FORMAT && decoded.version === 1
  const portable = current || previous || (decoded.format === OLD_FORMAT && decoded.version === 1)
  const oldLocal = legacy && decoded.format === undefined && (decoded.version === 1 || decoded.version === 2)
  if (!portable && !oldLocal) throw new Error('This settings backup format is unsupported.')

  const entries = new Map<string, SettingValue>()
  for (const [key, value] of Object.entries(decoded.values)) {
    const valid = current ? settingValue(value) : legacyValue(value, previous)
    if (/^[A-Za-z][A-Za-z0-9_]{0,79}$/.test(key) && valid) {
      const [param, migrated] = current ? [key, value as SettingValue] : migrate(key, value as SettingValue)
      entries.set(param, migrated)
    } else if (portable) {
      throw new Error('This backup contains an invalid device setting.')
    }
  }
  if (!entries.size || entries.size > MAX_BACKUP_SETTINGS) throw new Error('This backup has an invalid number of device settings.')
  return { created: new Date(decoded.created).toISOString(), values: Object.fromEntries(entries) }
}

export function serializeDisplayBackup(backup: DisplayBackup) {
  const text = JSON.stringify({ format: FORMAT, version: 2, ...backup }, null, 2) + '\n'
  parseDisplayBackup(text)
  return text
}

function displayValue(item: DeviceSetting, value: SettingValue) {
  return formatSettingValue(item, value)
}

export function reviewDisplayBackup(backup: DisplayBackup, settings: SettingsCatalog) {
  const controls = settingsItems(settings)
  const known = new Set(controls.map(item => item.key))
  const items = controls.flatMap(item => {
    if (!Object.hasOwn(backup.values, item.key)) return []
    const value = backup.values[item.key]
    const supported = value === item.value || supportsSettingValue(item, value)
    const state = value === item.value ? 'same' : !supported ? 'incompatible' : item.disabledReason === null ? 'change' :
      canRestoreInactive(settings, item) ? 'inactive' : !settings.restoreInactive ? 'dependent' : 'incompatible'
    return [{ key: item.key, label: item.label, before: displayValue(item, item.value), after: supported ? displayValue(item, value) : null,
              state, reason: item.disabledReason, driving: item.driving === true } as const]
  })
  return { items, missing: Object.keys(backup.values).filter(key => !known.has(key)).length }
}

export function restoreReviewMatches(backup: DisplayBackup, reviewed: SettingsCatalog, current: SettingsCatalog) {
  const values = snapshotSettings(reviewed)
  for (const item of settingsItems(current)) {
    if (Object.hasOwn(backup.values, item.key) && values[item.key] !== item.value) return false
  }
  return JSON.stringify(reviewDisplayBackup(backup, reviewed)) === JSON.stringify(reviewDisplayBackup(backup, current))
}

/** The values a backup keeps: every setting Companion can write back (not read-only ones, nor text too long to store). */
export function snapshotSettings(settings: SettingsCatalog): Record<string, SettingValue> {
  return Object.fromEntries(settingsItems(settings).filter(item => !item.readOnly && settingValue(item.value)).map(item => [item.key, item.value]))
}

export async function restoreSettings(backup: DisplayBackup, settings: SettingsCatalog,
                                      write: (item: DeviceSetting, value: SettingValue) => Promise<SettingsCatalog>,
                                      confirmed: (catalog: SettingsCatalog) => void) {
  // The catalog groups dependent controls after their switches. Visit the children first,
  // then revisit any controls a parent enabled during this pass.
  const pending = new Set(settingsItems(settings).map(item => item.key).reverse().filter(key => Object.hasOwn(backup.values, key)))
  let current = settings
  let restored = 0
  const resolved = new Set<string>()
  let progressed = true
  while (pending.size && progressed) {
    progressed = false
    for (const key of pending) {
      const item = settingsItems(current).find(item => item.key === key)
      if (!item) continue
      const value = backup.values[key]
      if (item.value !== value) {
        if (!supportsSettingValue(item, value) || (item.disabledReason !== null && !canRestoreInactive(current, item))) continue
        const before = snapshotSettings(current)
        current = await write(item, value)
        confirmed(current)
        const controls = settingsItems(current)
        const actual = controls.find(control => control.key === key)
        if (actual?.value !== value) throw new Error(`The comma did not confirm ${item.label.toLowerCase()}.`)
        const changed = controls.find(control =>
          control.key !== key && Object.hasOwn(backup.values, control.key) && control.value !== before[control.key])
        if (changed) {
          if (resolved.has(changed.key)) throw new SettingsChanged(`The comma did not retain ${changed.label.toLowerCase()}.`)
          throw new SettingsChanged(`${changed.label} changed during the restore.`)
        }
        restored++
      }
      pending.delete(key)
      progressed = true
      resolved.add(key)
    }
  }
  const actual = new Map(settingsItems(current).map(item => [item.key, item]))
  for (const key of resolved) {
    const item = actual.get(key)
    if (item?.value !== backup.values[key]) throw new Error(`The comma did not retain ${item?.label.toLowerCase() ?? key}.`)
  }
  return { restored, skipped: Object.keys(backup.values).length - resolved.size }
}
