export const LIVE_FRESHNESS_MS = 500
export const LIVE_DISTANCE_GRID = [5, 10, 15, 20, 30, 45, 60, 80]
export type RoadLine = (number | null)[]
type Aged<T> = { age: number; value: T }
type Vehicle = { speedMps: number | null; setKph: number | null }
type Road = { path: RoadLine; left: RoadLine | null; right: RoadLine | null }
type Lead = { distanceM: number; offsetM: number | null }
type Assist = 'Standby' | 'Enabled' | 'Active'
type LiveFields = {
  vehicle: Vehicle
  road: Road
  lead: Lead
  assist: Assist
  battery: number
}
export type LiveSnapshot = {
  sequence: number; deviceTime: number; metric: boolean
} & { [K in keyof LiveFields]?: Aged<LiveFields[K]> }
export type LiveReading = { metric: boolean } & Partial<LiveFields>

function validInteger(value: unknown, min = 0, max = Number.MAX_SAFE_INTEGER): value is number {
  return typeof value === 'number' && Number.isSafeInteger(value) && value >= min && value <= max
}

function numeric(value: unknown, min: number, max: number, divisor = 1) {
  if (value === null) return null
  if (!validInteger(value, min, max)) throw new Error('Invalid live measurement.')
  return value / divisor
}

function group<T>(item: unknown, length: number, parse: (fields: unknown[]) => T): Aged<T> | undefined {
  if (item === undefined) return undefined
  if (!Array.isArray(item) || item.length !== length + 1 || !validInteger(item[0], 0, LIVE_FRESHNESS_MS - 1)) {
    throw new Error('Invalid live measurement age.')
  }
  return { age: item[0], value: parse(item.slice(1)) }
}

function line(value: unknown): RoadLine {
  if (!Array.isArray(value) || value.length !== LIVE_DISTANCE_GRID.length) throw new Error('Invalid road geometry.')
  return value.map(point => numeric(point, -10000, 10000, 100))
}

export function parseLiveSnapshot(raw: unknown, sequence: number): LiveSnapshot {
  if (!raw || typeof raw !== 'object' || Array.isArray(raw)) throw new Error('Invalid live snapshot.')
  const row = raw as Record<string, unknown>
  if (row.v !== 1 || row.q !== sequence || !validInteger(row.t) || typeof row.m !== 'boolean') {
    throw new Error('Unsupported live telemetry format.')
  }
  return {
    sequence, deviceTime: row.t, metric: row.m,
    vehicle: group(row.c, 2, ([speed, set]) => ({ speedMps: numeric(speed, -3000, 12000, 100), setKph: numeric(set, 0, 2550, 10) })),
    assist: group(row.s, 1, ([state]) => {
      if (!validInteger(state, 0, 2)) throw new Error('Invalid driving-assist state.')
      return (['Standby', 'Enabled', 'Active'] as const)[state]
    }),
    road: group(row.r, 3, ([path, left, right]) => ({
      path: line(path), left: left === null ? null : line(left), right: right === null ? null : line(right),
    })),
    lead: group(row.l, 2, ([distance, offset]) => {
      if (!validInteger(distance, 0, 2500)) throw new Error('Invalid lead vehicle range.')
      return { distanceM: distance / 10, offsetM: numeric(offset, -3000, 3000, 100) }
    }),
    battery: group(row.b, 1, ([charge]) => {
      if (!validInteger(charge, 0, 100)) throw new Error('Invalid battery charge.')
      return charge
    }),
  }
}

export function freshLiveReading(frame: LiveSnapshot, elapsedMs: number): { reading: LiveReading | null; expiresIn: number } {
  let expiresIn = Infinity
  const fresh = <T>(field: Aged<T> | undefined) => {
    if (!field || field.age + elapsedMs >= LIVE_FRESHNESS_MS) return undefined
    expiresIn = Math.min(expiresIn, LIVE_FRESHNESS_MS - field.age - elapsedMs)
    return field.value
  }
  const reading = { metric: frame.metric, vehicle: fresh(frame.vehicle), road: fresh(frame.road),
    assist: fresh(frame.assist), lead: fresh(frame.lead), battery: fresh(frame.battery) }
  return { reading: Number.isFinite(expiresIn) ? reading : null, expiresIn }
}
