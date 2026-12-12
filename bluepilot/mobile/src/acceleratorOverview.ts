const SOURCES = ['jetlink', 'chestnut', 'none', 'unknown'] as const
const STATES = ['ready', 'preparing', 'connecting', 'reconnecting', 'failed', 'unavailable', 'off',
  'uncompiled', 'disconnected', 'unknown'] as const
export const METRICS = {
  temperature: ['GPU temperature', '°C', 100], gpu: ['GPU load', '%', 100], power: ['Power', 'W', 25],
  memoryTemperature: ['Memory temperature', '°C', 100], powerLimit: ['Power limit', 'W', 0], clock: ['GPU clock', 'MHz', 0],
  fan: ['Fan', 'rpm', 0], voltage: ['Supply', 'V', 0], current: ['Current', 'A', 0], statusRoundTrip: ['Status round trip', 'ms', 0],
} as const
export type Measure = keyof typeof METRICS
type Measurements = Partial<Record<Measure, number>>
type Reading = { values: Measurements; stamp: number; ageMs: number }
export type AcceleratorOverview = {
  revision: 1; source: typeof SOURCES[number]; state: typeof STATES[number]; connected: boolean
  transport: 'usb' | 'ios' | null; usbGeneration: number | null; hostEpoch: number
  onDevice: string; external: string | null; selectedExternal: string | null; progress: number | null; readings: Reading | null
}
export type AcceleratorTrend = { epoch: number; points: { at: number; stamp: number; values: Measurements }[] }

const SAMPLE_EXPIRY = 8_000
const MAX_TREND_GAP = 5_000
const record = (value: unknown): value is Record<string, unknown> => value !== null && typeof value === 'object' && !Array.isArray(value)
const text = (value: unknown): value is string => typeof value === 'string' && value.length > 0 && value.length <= 120
const integer = (value: unknown, max: number): value is number =>
  typeof value === 'number' && Number.isSafeInteger(value) && value >= 0 && value <= max
const member = <T extends string>(values: readonly T[], candidate: unknown): candidate is T =>
  typeof candidate === 'string' && values.some(value => value === candidate)

export function parseAcceleratorOverview(value: unknown): AcceleratorOverview {
  if (!record(value) || value.revision !== 1 || !member(SOURCES, value.source) || !member(STATES, value.state) ||
      typeof value.connected !== 'boolean' || (value.transport !== null && value.transport !== 'usb' && value.transport !== 'ios') ||
      (value.usbGeneration !== null && !integer(value.usbGeneration, 3)) || !integer(value.hostEpoch, Number.MAX_SAFE_INTEGER) ||
      !text(value.onDevice) || (value.external !== null && !text(value.external)) ||
      (value.selectedExternal !== null && !text(value.selectedExternal)) ||
      (value.progress !== null && !integer(value.progress, 100))) {
    throw new Error('Unsupported accelerator status from the comma.')
  }
  const sample = value.readings
  let readings: Reading | null = null
  if (sample !== null) {
    if (!record(sample) || !record(sample.values) || !integer(sample.stamp, Number.MAX_SAFE_INTEGER) ||
        !integer(sample.ageMs, SAMPLE_EXPIRY)) throw new Error('Invalid accelerator readings.')
    const values: Measurements = {}
    for (const key of Object.keys(METRICS) as Measure[]) {
      const measurement = sample.values[key]
      if (typeof measurement === 'number' && Math.abs(measurement) <= 100_000) values[key] = measurement
    }
    if (Object.keys(values).length) readings = { values, stamp: sample.stamp, ageMs: sample.ageMs }
  }
  return { revision: 1, source: value.source, state: value.state, connected: value.connected,
    transport: value.transport, usbGeneration: value.usbGeneration, hostEpoch: value.hostEpoch,
    onDevice: value.onDevice, external: value.external, selectedExternal: value.selectedExternal, progress: value.progress, readings }
}

export function advanceAcceleratorTrend(previous: AcceleratorTrend | null, snapshot: AcceleratorOverview,
                                        now: number, transferMs: number): AcceleratorTrend | null {
  const sample = snapshot.readings
  if (!sample || !snapshot.connected || sample.ageMs + transferMs >= SAMPLE_EXPIRY) return null
  const at = now - sample.ageMs - transferMs
  const last = previous?.points.at(-1)
  const points = previous?.epoch === snapshot.hostEpoch && last && sample.stamp >= last.stamp &&
    at - last.at <= MAX_TREND_GAP ? previous.points : []
  if (points.length && last?.stamp === sample.stamp) return previous
  return { epoch: snapshot.hostEpoch,
    points: [...points.filter(point => now - point.at < 60_000), { at, stamp: sample.stamp, values: sample.values }].slice(-60) }
}
