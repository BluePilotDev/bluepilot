import { cloudMetadata, isCommaToken } from './commaCloud.ts'
import type { CloudDevice, CloudRoute, CloudRouteMetadata } from './commaCloud'
import type { CloudSegmentEvents } from './cloudTimeline'

const KEY = 'companion-uploaded-drives-v1'
const ROUTE_LIMIT = 180
const EVENT_ROUTE_LIMIT = 6
const EVENT_FILE_LIMIT = 48
const CACHE_LIMIT = 1_250_000
const DEVICE_ID = /^[A-Za-z0-9]{16}$/
const ACCOUNT_SCOPE = /^[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}$/

export type CloudAccount = { token: string; scope: string }
export type CloudLibrary = {
  devices: CloudDevice[] | null; device: string; routes: CloudRouteMetadata[]
  events: [string, CloudSegmentEvents[]][]; checkedAt: number | null
}
export const emptyCloudLibrary: CloudLibrary = { devices: null, device: '', routes: [], events: [], checkedAt: null }

export function cloudAccount(value: unknown): CloudAccount | null {
  if (typeof value === 'string' && isCommaToken(value)) return { token: value, scope: crypto.randomUUID() }
  if (value && typeof value === 'object' && 'token' in value && 'scope' in value && typeof value.token === 'string' &&
      isCommaToken(value.token) && typeof value.scope === 'string' && ACCOUNT_SCOPE.test(value.scope)) {
    return { token: value.token, scope: value.scope }
  }
  return null
}

export function mergeCloudRoutes(library: CloudLibrary, routes: CloudRouteMetadata[]) {
  const merged = new Map(library.routes.map(route => [route.fullname, route]))
  for (const route of routes) merged.set(route.fullname, route)
  return [...merged.values()].sort((a, b) => b.start_time_utc_millis - a.start_time_utc_millis)
}

export function retainCloudEvents(library: CloudLibrary, name: string, files: CloudSegmentEvents[]) {
  const existing = library.events.find(([key]) => key === name)?.[1] ?? []
  const updated = new Map(existing.map(file => [file.segment, file]))
  for (const file of files) updated.set(file.segment, file)
  const ordered = [...updated.values()].sort((a, b) => a.segment - b.segment)
  // Keep the first event file for the road-video origin and the most recently loaded coverage.
  const bounded = ordered.length > EVENT_FILE_LIMIT ? [ordered[0], ...ordered.slice(1 - EVENT_FILE_LIMIT)] : ordered
  const entry: [string, CloudSegmentEvents[]] = [name, bounded]
  return [entry, ...library.events.filter(([key]) => key !== name)].slice(0, EVENT_ROUTE_LIMIT)
}

export function encodeCloudLibrary(scope: string, library: CloudLibrary) {
  const routes = library.routes.slice(0, ROUTE_LIMIT).flatMap(route => {
    const metadata = cloudMetadata(route, route.fullname.split('|')[0])
    return metadata ? [metadata] : []
  })
  const names = new Set(routes.map(route => route.fullname))
  const events = library.events.filter(([name]) => names.has(name)).slice(0, EVENT_ROUTE_LIMIT)
  const encode = () => JSON.stringify({ scope, devices: library.devices, device: library.device, checkedAt: library.checkedAt, routes, events })
  let raw = encode()
  while (raw.length > CACHE_LIMIT && events.length) {
    events.pop()
    raw = encode()
  }
  while (raw.length > CACHE_LIMIT && routes.length) {
    routes.splice(Math.ceil(routes.length / 2))
    if (routes.length === 1) routes.pop()
    raw = encode()
  }
  return raw
}

type CacheShape = CloudLibrary & { scope: string }

export function decodeCloudLibrary(raw: string | null, scope: string): CloudLibrary {
  if (!raw || raw.length > CACHE_LIMIT || !ACCOUNT_SCOPE.test(scope)) return emptyCloudLibrary
  try {
    const data = JSON.parse(raw) as CacheShape
    if (!data || data.scope !== scope || !Array.isArray(data.devices) || !Array.isArray(data.routes)) return emptyCloudLibrary
    const devices = data.devices.filter(device => typeof device?.dongle_id === 'string' && DEVICE_ID.test(device.dongle_id))
      .map(device => ({ dongle_id: device.dongle_id, alias: typeof device.alias === 'string' ? device.alias.slice(0, 80) : null }))
    const ids = new Set(devices.map(device => device.dongle_id))
    const routes = (data.routes as CloudRoute[]).slice(0, ROUTE_LIMIT).flatMap(route => {
      const id = typeof route?.fullname === 'string' ? route.fullname.split('|')[0] : ''
      const metadata = ids.has(id) ? cloudMetadata(route, id) : null
      return metadata ? [metadata] : []
    })
    const names = new Set(routes.map(route => route.fullname))
    const events = Array.isArray(data.events) ? data.events.slice(0, EVENT_ROUTE_LIMIT).flatMap(row => {
      if (!Array.isArray(row) || !names.has(row[0]) || !Array.isArray(row[1])) return []
      const files = row[1].slice(0, EVENT_FILE_LIMIT).filter(file => Number.isInteger(file?.segment) && file.segment >= 0 &&
        (file.firstFrame === null || Number.isFinite(file.firstFrame)) && Array.isArray(file.markers) && Array.isArray(file.states))
        .map(file => ({ ...file, markers: file.markers.filter(marker => Number.isFinite(marker?.time) &&
          ['tag', 'alert', 'disengagement'].includes(marker.kind) && typeof marker.name === 'string'),
        states: file.states.filter(state => Number.isFinite(state?.time) && (state.enabled === undefined || typeof state.enabled === 'boolean') &&
          (state.alert === undefined || state.alert === null || typeof state.alert === 'string')) }))
      return [[row[0], files] as [string, CloudSegmentEvents[]]]
    }) : []
    const checkedAt = data.checkedAt
    return { devices, device: ids.has(data.device) ? data.device : devices[0]?.dongle_id ?? '', routes, events,
      checkedAt: checkedAt !== null && Number.isSafeInteger(checkedAt) && checkedAt > 0 && checkedAt <= Date.now() ? checkedAt : null }
  } catch {
    return emptyCloudLibrary
  }
}

export function readCloudLibrary(scope: string) {
  try { return decodeCloudLibrary(localStorage.getItem(KEY), scope) } catch { return emptyCloudLibrary }
}

export function saveCloudLibrary(scope: string, library: CloudLibrary) {
  try { localStorage.setItem(KEY, encodeCloudLibrary(scope, library)) } catch {
    // Keep the active library available in memory when local storage is unavailable.
  }
}

export function clearCloudLibrary() {
  try { localStorage.removeItem(KEY) } catch {
    // The cache is usable only with the scope stored alongside the account token.
  }
}
