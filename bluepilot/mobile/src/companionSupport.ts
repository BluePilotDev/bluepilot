import type { DeviceWarning } from './companionApi'

const SERVICES = ['radio', 'companion', 'network'] as const
const SERVICE_STATES = ['active', 'inactive', 'failed', 'activating', 'deactivating', 'reloading', 'maintenance', 'unknown'] as const
const RESULTS = ['success', 'exit-code', 'signal', 'core-dump', 'watchdog', 'timeout', 'resources', 'start-limit-hit'] as const
const WIFI_STATES = ['unknown', 'unmanaged', 'unavailable', 'disconnected', 'connecting', 'connected', 'disconnecting', 'failed'] as const
const REASONS = ['advertising_failed', 'registration_retry'] as const
/** How long a Bluetooth warning stays on Home after the comma last logged it. */
export const RECENT_WARNING_SECONDS = 15 * 60

const componentName = (component: DeviceWarning['component']) => component === 'radio' ? 'Bluetooth radio' : 'Companion service'

export function warningTitle(entry: DeviceWarning) {
  switch (entry.reason) {
    case 'advertising_failed': return 'Bluetooth advertising failed'
    case 'registration_retry': return 'Companion registration retried'
    default: return componentName(entry.component)
  }
}

/**
 * The newest warning the comma logged in the last 15 minutes and its age in seconds, or null. The comma reports each
 * kind of warning since it booted, so older ones would stay on Home until the next reboot.
 */
export function recentWarning(warnings: readonly DeviceWarning[] | null | undefined, now: number) {
  const warning = warnings?.reduce<DeviceWarning | undefined>((newest, entry) => !newest || entry.time > newest.time ? entry : newest, undefined)
  if (!warning) return null
  const age = now / 1000 - warning.time
  // A comma clock well ahead of the phone's says nothing about when it happened.
  if (age < -120 || age >= RECENT_WARNING_SECONDS) return null
  return { warning, age: Math.max(0, Math.round(age)) }
}
const ACCELERATOR_LABELS = {
  LOAD_FAILED: 'JetLink load failed',
  LINK_OPEN_FAILED: 'Host link could not open',
  PROVISIONING: 'Provisioning failed',
  MODEL_DOWNLOAD: 'Model download failed',
  ENGINE_BUILD: 'Model engine build failed',
  CHARGE_GUARD: 'Phone charging guard check failed',
  HOST_STATS: 'Jetson status unavailable',
  MODEL_LIST: 'Model catalog unavailable',
  HOST_TIMEOUT: 'Host connection timed out',
  PHONE_LISTENER: 'Phone listener failed',
  FRAME_TIMEOUT: 'Host frame timed out',
  HOST_DISCONNECTED: 'Host disconnected',
  USB_RETRY: 'USB connection retried',
  JETLINK_LOG: 'JetLink logged an error',
  USB_MISSING: 'Chestnut missing from USB',
  OVERHEATED: 'Chestnut overheated',
  PCIE_UNAVAILABLE: 'GPU link unavailable',
  MODEL_ERROR: 'Model execution failed',
  FIRMWARE_FAILED: 'Firmware update failed',
  USB_SLOW: 'USB running at reduced speed',
  MODEL_UNAVAILABLE: 'Compatible model unavailable',
  POWER_RESTORED: '12V power restored',
  POWER_DISCONNECTED: '12V power disconnected',
  POWER_LOST: '12V power lost',
  FIRMWARE_OUTDATED: 'Firmware out of date',
  STATE_READ_FAILED: 'Chestnut status read failed',
} as const

type ServiceName = typeof SERVICES[number]
type UnitState = { state: typeof SERVICE_STATES[number]; result: typeof RESULTS[number] | null; restarts: number | null }
type AcceleratorCode = keyof typeof ACCELERATOR_LABELS
type AcceleratorAlert = { code: AcceleratorCode; severity: 'warning' | 'error' }
type AcceleratorHistory = { alerts: AcceleratorAlert[]; recent: (AcceleratorAlert & { timestamp: number | null; count: number })[] }
type AcceleratorSupport = { logAvailable: boolean; jetlink: AcceleratorHistory; chestnut: AcceleratorHistory }
export type CompanionSupport = {
  revision: 1; services: Record<ServiceName, UnitState>
  bluetooth: { powered: boolean | null; advertisements: number | null }
  wifi: { state: typeof WIFI_STATES[number]; hotspotSupported: boolean | null }
  events: DeviceWarning[] | null
  accelerator?: AcceleratorSupport
}

const record = (value: unknown): value is Record<string, unknown> => value !== null && typeof value === 'object' && !Array.isArray(value)
const member = <T extends string>(values: readonly T[], candidate: unknown): candidate is T =>
  typeof candidate === 'string' && values.some(value => value === candidate)
const count = (value: unknown, limit: number) =>
  typeof value === 'number' && Number.isSafeInteger(value) && value >= 0 && value <= limit ? value : null
const knownBool = (value: unknown) => typeof value === 'boolean' ? value : null

function parseAcceleratorAlert(value: unknown): AcceleratorAlert | null {
  if (!record(value) || (value.severity !== 'warning' && value.severity !== 'error') ||
      typeof value.code !== 'string' || !Object.hasOwn(ACCELERATOR_LABELS, value.code)) return null
  return { code: value.code as AcceleratorCode, severity: value.severity }
}

function parseAcceleratorHistory(value: unknown): AcceleratorHistory | null {
  if (!record(value) || !Array.isArray(value.alerts) || value.alerts.length > 8 ||
      !Array.isArray(value.recent) || value.recent.length > 5) return null
  const alerts = value.alerts.map(parseAcceleratorAlert).filter(entry => entry !== null)
  const recent = value.recent.flatMap((item: unknown) => {
    const event = parseAcceleratorAlert(item)
    if (!event || !record(item)) return []
    const occurrences = count(item.count, 12)
    const timestamp = count(item.timestamp, 253402300799)
    if (!occurrences || (item.timestamp !== null && !timestamp)) return []
    return [{ ...event, timestamp, count: occurrences }]
  })
  return { alerts, recent }
}

function parseAcceleratorSupport(value: unknown): AcceleratorSupport | undefined {
  if (!record(value) || typeof value.logAvailable !== 'boolean') return undefined
  const jetlink = parseAcceleratorHistory(value.jetlink)
  const chestnut = parseAcceleratorHistory(value.chestnut)
  return jetlink && chestnut ? { jetlink, chestnut, logAvailable: value.logAvailable } : undefined
}

export function parseCompanionSupport(value: unknown): CompanionSupport {
  if (!record(value) || value.revision !== 1 || !record(value.services) || !record(value.bluetooth) || !record(value.wifi) ||
      (value.events !== null && (!Array.isArray(value.events) || value.events.length > 12))) {
    throw new Error('Unsupported support details from the comma.')
  }
  const services = value.services
  function unit(name: ServiceName): UnitState {
    const state = services[name]
    if (!record(state)) return { state: 'unknown', result: null, restarts: null }
    return { state: member(SERVICE_STATES, state.state) ? state.state : 'unknown',
      result: member(RESULTS, state.result) ? state.result : null, restarts: count(state.restarts, 2 ** 32 - 1) }
  }
  const events: DeviceWarning[] | null = value.events?.flatMap((entry: unknown) => {
    if (!record(entry) || (entry.level !== 'warning' && entry.level !== 'error') ||
        (entry.component !== 'radio' && entry.component !== 'companion')) return []
    const time = count(entry.time, 253402300799)
    if (!time) return []
    return [{ time, level: entry.level, component: entry.component,
      ...(member(REASONS, entry.reason) ? { reason: entry.reason } : {}) }]
  }) ?? null
  const accelerator = parseAcceleratorSupport(value.accelerator)
  return {
    revision: 1, services: { radio: unit('radio'), companion: unit('companion'), network: unit('network') },
    bluetooth: { powered: knownBool(value.bluetooth.powered), advertisements: count(value.bluetooth.advertisements, 255) },
    wifi: { state: member(WIFI_STATES, value.wifi.state) ? value.wifi.state : 'unknown',
      hotspotSupported: knownBool(value.wifi.hotspotSupported) },
    events,
    ...(accelerator && { accelerator }),
  }
}

const PHONE_EVENTS = {
  paired: 'Bluetooth pairing completed', reconnect_ok: 'Bluetooth reconnect completed', reconnect_failed: 'Bluetooth reconnect failed',
  media_authorization_failed: 'Video authorization failed', media_wifi_unreachable: 'Wi-Fi media endpoint unreachable',
  media_receive_failed: 'Video transfer failed', hotspot_join_failed: 'Temporary hotspot join failed',
  hotspot_receive_failed: 'Video transfer over the temporary hotspot failed', hotspot_receive_ok: 'Video received over the temporary hotspot',
} as const
type PhoneEvent = keyof typeof PHONE_EVENTS
const phoneHistory = new Map<string, { code: PhoneEvent; time: number }[]>()

export function notePhoneEvent(identity: string, code: PhoneEvent) {
  const history = phoneHistory.get(identity) ?? []
  phoneHistory.delete(identity)
  phoneHistory.set(identity, [...history.slice(-11), { code, time: Date.now() }])
  const oldest = phoneHistory.keys().next().value
  if (oldest !== undefined && phoneHistory.size > 4) phoneHistory.delete(oldest)
}

export function phoneSupportLines(identity: string | null) {
  return identity ? (phoneHistory.get(identity) ?? []).map(entry =>
    `${new Date(entry.time).toISOString()} · ${PHONE_EVENTS[entry.code]}`) : []
}

export function clearPhoneSupportHistory() {
  phoneHistory.clear()
}

const yesNo = (value: boolean | null) => value === null ? 'unavailable' : value ? 'yes' : 'no'

function acceleratorSupportLines(details: AcceleratorSupport) {
  const describe = (item: AcceleratorAlert) => `${ACCELERATOR_LABELS[item.code]} (${item.code})`
  return (['jetlink', 'chestnut'] as const).flatMap(source => {
    const log = details[source]
    return [
      '', source === 'jetlink' ? 'JetLink' : 'Chestnut',
      ...log.alerts.map(item => `Active ${item.severity} · ${describe(item)}`),
      ...log.recent.map(item => [
        item.timestamp === null ? null : new Date(item.timestamp * 1000).toISOString(),
        item.severity === 'error' ? 'Error' : 'Warning',
        describe(item),
        item.count > 1 ? `${item.count} occurrences in sampled logs` : null,
      ].filter(Boolean).join(' · ')),
      ...(!details.logAvailable ? ['Log history unavailable.'] :
        log.recent.length === 0 ? ['No errors or warnings in sampled logs.'] : []),
    ]
  })
}

export function supportDeviceLines(details: CompanionSupport) {
  const names = { radio: 'Bluetooth radio', companion: 'Companion service', network: 'NetworkManager' }
  return [
    ...SERVICES.map(key => {
      const unit = details.services[key]
      return `${names[key]}: ${unit.state}${unit.result ? ` (${unit.result})` : ''}` +
        (unit.restarts === null ? '' : `, ${unit.restarts} restarts`)
    }),
    `Bluetooth powered: ${yesNo(details.bluetooth.powered)}`,
    `Active Bluetooth advertisements: ${details.bluetooth.advertisements ?? 'unavailable'}`,
    `Wi-Fi adapter: ${details.wifi.state}`,
    `Temporary hotspot supported: ${yesNo(details.wifi.hotspotSupported)}`,
    ...(details.accelerator ? acceleratorSupportLines(details.accelerator) : []),
  ]
}
