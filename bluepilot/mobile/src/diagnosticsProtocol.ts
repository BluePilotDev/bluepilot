import { gcm } from '@noble/ciphers/aes.js'
import { hexToBytes, utf8ToBytes } from '@noble/hashes/utils.js'

/** Wire format of the comma's Diagnostics commands (bluepilot/system/bluetooth/diagnostic_tools.py). */
export const DIAGNOSTICS = {
  sources: 80, open: 81, follow: 82, older: 83, health: 84, params: 85, arm: 86, confirm: 87, wifi: 88,
} as const
export type DiagnosticsRead = 'sources' | 'open' | 'follow' | 'older' | 'health' | 'params'

export type LogLevel = 'D' | 'I' | 'W' | 'E' | 'C'
export const LOG_LEVELS: readonly LogLevel[] = ['D', 'I', 'W', 'E', 'C']
export type LogLine = { time: number | null; level: LogLevel | null; text: string }
export type LogGroup = 'live' | 'openpilot' | 'system' | 'crashes' | 'bluepilot'
export type LogSource = { id: string; label: string; group: LogGroup; follow: boolean }
export type LogLink = 'ble' | 'wifi'
export type LogPage = {
  source: string | null; lines: LogLine[]; link: LogLink; more: boolean; older: boolean; skipped: number; error?: string
}

export type ProcessRow = { name: string; running: boolean; shouldBeRunning: boolean; exitCode: number; pid: number | null; restarts: number }
export type CanBus = {
  bus: number; busOff: boolean; busOffCount: number | null; errorWarning: boolean; errorPassive: boolean
  receiveErrors: number | null; transmitErrors: number | null; totalErrors: number | null; totalRx: number | null; totalTx: number | null
  lastError: string | null
}
export type PandaHealth = {
  type: string | null; ignitionLine: boolean; ignitionCan: boolean; controlsAllowed: boolean; safetyModel: string | null
  faultStatus: string | null; faults: string[]; harness: string | null; uptime: number | null; voltage: number | null
  current: number | null; heartbeatLost: boolean; rxOverflow: number | null; txOverflow: number | null; can: CanBus[]
}
export type DeviceAction = 'restart_openpilot' | 'restart_ui' | 'reboot' | 'clear_crashes' | 'restart_process'
export const DEVICE_ACTIONS: readonly DeviceAction[] = ['restart_openpilot', 'restart_ui', 'reboot', 'clear_crashes', 'restart_process']
/** A comma older than the action reports no reason for it. */
export const OLDER_COMMA = 'Update BluePilot on the comma to use this.'
/** Arm number for restart_process: the action number plus (index into health.restartable + 1) << 8. */
export const actionArgument = (action: DeviceAction, process?: number) =>
  (DEVICE_ACTIONS.indexOf(action) + 1) | (action === 'restart_process' && process !== undefined ? (process + 1) << 8 : 0)

/** One ECU version the car reported. logging: read for the logs only, not used to fingerprint. */
export type FirmwareInfo = { ecu: string | null; address: string; version: string; logging: boolean }
/** Saved vehicle identity from CarParams. vin and firmware are absent from an older comma. */
export type VehicleInfo = {
  brand: string | null; fingerprint: string; fuzzy: boolean; longitudinal: boolean; steerControl: string | null; radar: boolean
  firmwareCount: number; wheelbase: number | null; steerRatio: number | null; mass: number | null
  vin?: string | null; firmware?: FirmwareInfo[]
}
/** Mount angles in degrees. limits are calibrationd's accepted pitch and yaw range. */
export type CalibrationInfo = {
  source: 'live' | 'saved'; status: 'uncalibrated' | 'calibrated' | 'invalid' | 'recalibrating' | null; percent: number | null
  validBlocks: number | null; roll: number | null; pitch: number | null; yaw: number | null; height: number | null
  limits: { pitch: (number | null)[]; yaw: (number | null)[] } | null
}
export type LearnedInfo = {
  source: 'live' | 'saved'
  steering: { valid: boolean; steerRatio: number | null; stiffness: number | null; angleOffset: number | null } | null
  torque: { valid: boolean; used: boolean; latAccelFactor: number | null; latAccelOffset: number | null; friction: number | null
    points: number | null; percent: number | null } | null
}
export type ModelTiming = { executionMs: number | null; frameDrop: number | null }
export type DeviceHealth = {
  offroad: boolean
  uptime: number | null
  load: (number | null)[]
  processes: ProcessRow[] | null
  device: {
    started: boolean; thermalStatus: string | null; cpu: number[]; cpuTemp: (number | null)[]; gpuTemp: (number | null)[]
    memoryTemp: number | null; maxTemp: number | null; memoryPercent: number | null; gpuPercent?: number | null; fanPercent: number | null
    powerDraw: number | null; freeSpacePercent: number | null; networkType: string | null; networkStrength: string | null
    networkMetered: boolean
  } | null
  fanRpm: number | null
  pandas: PandaHealth[]
  memory: { total: number | null; available: number | null } | null
  network: { wifi: string; address: string | null; hotspotSupported: boolean | null }
  storage: { path: string; total: number; free: number }[]
  versions: { agnos: string | null; bluepilot: string | null; openpilot: string | null; branch: string | null; commit: string | null; commitDate: string | null }
  actions: Record<DeviceAction, string | null>
  /** Newer commas only: processes that restart_process can restart, by index. */
  restartable: string[]
  vehicle: VehicleInfo | null
  calibration: CalibrationInfo | null
  learned: LearnedInfo | null
  model: ModelTiming | null
}
export type ParamEntry = { key: string; value?: string | null; hidden?: true; bytes?: number; length?: number }
export type ParamsPage = { total: number; offset: number; params: ParamEntry[]; nextOffset: number | null }
export type ActionArmed = { action: DeviceAction; token: number; expiresIn: number; process?: string }
export type ActionResult = { action: DeviceAction; done?: true; detail?: string; error?: string; process?: string }
export type WifiGrant = { address: string; proofKey: string; token: string; key: string }

function fail(what: string): never {
  throw new Error(`Unexpected ${what} from the comma.`)
}

const isObject = (value: unknown): value is Record<string, unknown> => Boolean(value) && typeof value === 'object' && !Array.isArray(value)
const isText = (value: unknown, limit = 4096): value is string => typeof value === 'string' && value.length <= limit
const optionalNumber = (value: unknown) => typeof value === 'number' && Number.isFinite(value) ? value : null
const GROUPS: readonly LogGroup[] = ['live', 'openpilot', 'system', 'crashes', 'bluepilot']

export function parseLogSources(value: unknown): LogSource[] {
  if (!isObject(value) || value.revision !== 1 || !Array.isArray(value.sources) || value.sources.length > 200) fail('log list')
  return value.sources.map(source => {
    if (!isObject(source) || !isText(source.id, 512) || !isText(source.label, 200) || !GROUPS.includes(source.group as LogGroup) ||
        typeof source.follow !== 'boolean') fail('log source')
    return { id: source.id, label: source.label, group: source.group as LogGroup, follow: source.follow }
  })
}

export function parseLogLine(value: unknown): LogLine {
  if (!Array.isArray(value) || value.length !== 3 || !isText(value[2], 8192)) fail('log line')
  const [time, level] = value
  if (time !== null && optionalNumber(time) === null) fail('log time')
  if (level !== null && !LOG_LEVELS.includes(level as LogLevel)) fail('log level')
  return { time: time as number | null, level: level as LogLevel | null, text: value[2] }
}

export function parseLogPage(value: unknown): LogPage {
  if (!isObject(value) || !Array.isArray(value.lines) || (value.link !== 'ble' && value.link !== 'wifi')) fail('log page')
  if (value.source !== null && !isText(value.source, 512)) fail('log page')
  const skipped = optionalNumber(value.skipped) ?? 0
  return {
    source: value.source as string | null, lines: value.lines.map(parseLogLine), link: value.link,
    more: value.more === true, older: value.older === true, skipped: Math.max(0, skipped),
    ...(isText(value.error, 300) ? { error: value.error } : {}),
  }
}

export function parseHealth(value: unknown): DeviceHealth {
  if (!isObject(value) || value.revision !== 1 || typeof value.offroad !== 'boolean' || !isObject(value.network) ||
      !Array.isArray(value.storage) || !isObject(value.versions) || !isObject(value.actions) || !Array.isArray(value.pandas)) fail('device health')
  if (value.processes !== null && !Array.isArray(value.processes)) fail('process list')
  const actions = {} as Record<DeviceAction, string | null>
  for (const action of DEVICE_ACTIONS) {
    const reason = value.actions[action]
    if (reason === undefined) { actions[action] = OLDER_COMMA; continue }
    if (reason !== null && !isText(reason, 300)) fail('device action list')
    actions[action] = reason as string | null
  }
  const restartable = Array.isArray(value.restartable) && value.restartable.every(name => isText(name, 64))
    ? value.restartable as string[] : []
  const section = <T,>(entry: unknown) => isObject(entry) ? entry as T : null
  return {
    ...(value as unknown as DeviceHealth), actions, restartable,
    vehicle: section<VehicleInfo>(value.vehicle), calibration: section<CalibrationInfo>(value.calibration),
    learned: section<LearnedInfo>(value.learned), model: section<ModelTiming>(value.model),
  }
}

export function parseParamsPage(value: unknown): ParamsPage {
  if (!isObject(value) || value.revision !== 1 || !Array.isArray(value.params) || typeof value.total !== 'number' ||
      typeof value.offset !== 'number' || (value.nextOffset !== null && typeof value.nextOffset !== 'number')) fail('params page')
  const params = value.params.map(entry => {
    if (!isObject(entry) || !isText(entry.key, 200)) fail('param')
    if (entry.hidden === true) return { key: entry.key, hidden: true as const }
    if (typeof entry.bytes === 'number') return { key: entry.key, bytes: entry.bytes }
    if (entry.value !== null && !isText(entry.value, 400)) fail('param value')
    return { key: entry.key, value: entry.value as string | null, ...(typeof entry.length === 'number' ? { length: entry.length } : {}) }
  })
  return { total: value.total, offset: value.offset, params, nextOffset: value.nextOffset as number | null }
}

export function parseArmed(value: unknown): ActionArmed | ActionResult {
  if (!isObject(value) || !DEVICE_ACTIONS.includes(value.action as DeviceAction)) fail('action reply')
  if (isText(value.error, 300)) return { action: value.action as DeviceAction, error: value.error }
  if (!Number.isInteger(value.token) || (value.token as number) <= 0 || (value.token as number) >= 2 ** 24 ||
      typeof value.expiresIn !== 'number') fail('action reply')
  return { action: value.action as DeviceAction, token: value.token as number, expiresIn: value.expiresIn,
    ...(isText(value.process, 64) ? { process: value.process } : {}) }
}

export function parseActionResult(value: unknown): ActionResult {
  if (!isObject(value) || !DEVICE_ACTIONS.includes(value.action as DeviceAction)) fail('action result')
  return {
    action: value.action as DeviceAction,
    ...(value.done === true ? { done: true as const } : {}),
    ...(isText(value.detail, 300) ? { detail: value.detail } : {}),
    ...(isText(value.error, 300) ? { error: value.error } : {}),
    ...(isText(value.process, 64) ? { process: value.process } : {}),
  }
}

export function parseWifiGrant(value: unknown): WifiGrant | null {
  if (!isObject(value)) fail('Wi-Fi grant')
  if (value.address === null) return null
  if (!isText(value.address, 200) || !/^http:\/\/[\w.:[\]-]+$/.test(value.address) ||
      ![value.proofKey, value.token, value.key].every(part => typeof part === 'string' && /^[0-9a-f]{64}$/.test(part))) fail('Wi-Fi grant')
  return { address: value.address, proofKey: value.proofKey as string, token: value.token as string, key: value.key as string }
}

const WIFI_AAD = utf8ToBytes('BluePilot Companion logs')

/** Opens a Wi-Fi diagnostics reply: {nonce, data}, the JSON document sealed with the key from the Bluetooth grant. */
export function openWifiReply(keyHex: string, value: unknown): unknown {
  if (!isObject(value) || typeof value.nonce !== 'string' || !/^[0-9a-f]{24}$/.test(value.nonce) || typeof value.data !== 'string' ||
      value.data.length > 8 * 1024 * 1024) fail('Wi-Fi reply')
  const sealed = Uint8Array.from(atob(value.data), character => character.charCodeAt(0))
  const body = gcm(hexToBytes(keyHex), hexToBytes(value.nonce), WIFI_AAD).decrypt(sealed)
  return JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(body))
}
