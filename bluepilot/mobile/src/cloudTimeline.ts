import type { RouteEvent } from './companionApi'
import type { CloudRouteMetadata } from './commaCloud'
import type { ClipInfo } from './downloads'

type StateSample = { time: number; enabled?: boolean; alert?: string | null }
export type CloudSegmentEvents = { segment: number; firstFrame: number | null; markers: RouteEvent[]; states: StateSample[] }

export type CloudEvent = {
  type?: string; route_offset_millis?: number
  data?: { alertType?: string; alertStatus?: string; enabled?: boolean; event_type?: string }
}

const BOOKMARK_TYPES = new Set(['bookmark', 'flag', 'user_bookmark', 'user_flag'])
const MAX_EVENTS = 96
const MAX_STATES = 96
const MAX_TIME_SECONDS = 7 * 24 * 60 * 60

function eventTime(value: CloudEvent) {
  const offset = value?.route_offset_millis
  if (typeof offset === 'number' && Number.isFinite(offset) && offset >= 0 && offset <= MAX_TIME_SECONDS * 1000) return offset / 1000
}

function alertName(data: CloudEvent['data']) {
  return typeof data?.alertType === 'string' && data.alertType.trim() ? data.alertType.trim().slice(0, 80) : 'Alert'
}

export function cloudEvent(value: CloudEvent): RouteEvent | undefined {
  const time = eventTime(value)
  if (time === undefined) return undefined
  if (BOOKMARK_TYPES.has(value.type ?? '')) return { time, kind: 'tag', name: 'Driver bookmark' }
  if (value.type === 'disengage') return { time, kind: 'disengagement', name: 'Disengaged' }
  if (value.type === 'alert') return { time, kind: 'alert', name: alertName(value.data) }
}

export function summarizeCloudSegment(segment: number, items: CloudEvent[]): CloudSegmentEvents {
  const result: CloudSegmentEvents = { segment, firstFrame: null, markers: [], states: [] }
  let enabled: boolean | undefined
  let alert: string | null | undefined
  const ordered = items.flatMap(item => {
    const time = eventTime(item)
    return time === undefined ? [] : [{ item, time }]
  }).sort((a, b) => a.time - b.time)
  for (const { item, time } of ordered) {
    if (item.type === 'event' && item.data?.event_type === 'first_road_camera_frame') result.firstFrame ??= time
    const marker = cloudEvent(item)
    if (marker && result.markers.length < MAX_EVENTS) result.markers.push(marker)
    if (item.type !== 'state' || result.states.length >= MAX_STATES) continue
    const state: StateSample = { time }
    if (typeof item.data?.enabled === 'boolean' && enabled !== item.data.enabled) state.enabled = enabled = item.data.enabled
    const status = item.data?.alertStatus
    if (typeof status === 'string') {
      const next = status === 'normal' ? null : alertName(item.data)
      if (next !== alert) state.alert = alert = next
    }
    if (state.enabled !== undefined || state.alert !== undefined) result.states.push(state)
  }
  return result
}

export function cloudTimeline(files: CloudSegmentEvents[], firstSegment: number | undefined, duration: number) {
  const markers = new Map<string, RouteEvent>()
  const add = (event: RouteEvent) => {
    if (event.time <= duration) markers.set(JSON.stringify([event.time, event.kind, event.name]), event)
  }
  let enabled: boolean | undefined
  let alert: string | null | undefined
  let previousSegment = -2
  let videoOffset: number | null = null
  for (const file of [...files].sort((a, b) => a.segment - b.segment)) {
    if (file.segment === firstSegment) videoOffset = file.firstFrame
    if (file.segment !== previousSegment + 1) {
      enabled = undefined
      alert = undefined
    }
    previousSegment = file.segment
    file.markers.forEach(add)
    for (const state of file.states) {
      if (state.enabled !== undefined) {
        if (enabled === true && !state.enabled) add({ time: state.time, kind: 'disengagement', name: 'Disengaged' })
        enabled = state.enabled
      }
      if (state.alert !== undefined) {
        if (state.alert && state.alert !== alert) add({ time: state.time, kind: 'alert', name: state.alert })
        alert = state.alert
      }
    }
  }
  return { events: [...markers.values()].sort((a, b) => a.time - b.time), videoOffset }
}

export function cloudClipInfo(route: CloudRouteMetadata, segment: number, last: number,
                              files: CloudSegmentEvents[], duration: number, videoStart: number): ClipInfo {
  const { events, videoOffset } = cloudTimeline(files, segment, Infinity)
  const begin = videoOffset === null ? null : Math.max(0, videoOffset - videoStart)
  const [device, name] = route.fullname.split('|')
  return {
    timestamp: new Date(route.start_time_utc_millis).toISOString(), number: segment, metric: true,
    recording: { device, route: name, last, clock: begin === null ? undefined : {
      originMs: 0, firstMs: Math.round(begin * 1000), endMs: Math.round((begin + duration) * 1000),
      driveEndMs: route.end_time_utc_millis > route.start_time_utc_millis ?
        route.end_time_utc_millis - route.start_time_utc_millis : undefined,
    } },
    telemetry: { points: [], duration, events: begin === null ? [] : events.flatMap(event => {
      const time = event.time - begin
      return time >= 0 && time <= duration ? [{ ...event, time }] : []
    }) },
  }
}

/** Route-time intervals where openpilot was enabled, from uploaded state samples. A span stops at the end of the
 *  last loaded segment before a gap, so unloaded minutes are never shown as engaged. Segments are one minute long. */
export function cloudEngagement(files: CloudSegmentEvents[], duration: number) {
  const spans: { start: number; end: number }[] = []
  let open: number | null = null
  let previousSegment: number | null = null
  const close = (time: number) => {
    const end = Math.min(time, duration)
    if (open !== null && end > open) spans.push({ start: open, end })
    open = null
  }
  for (const file of [...files].sort((a, b) => a.segment - b.segment)) {
    if (previousSegment !== null && file.segment !== previousSegment + 1) close((previousSegment + 1) * 60)
    previousSegment = file.segment
    for (const state of file.states) {
      if (state.enabled === true && open === null) open = state.time
      else if (state.enabled === false) close(state.time)
    }
  }
  if (previousSegment !== null) close((previousSegment + 1) * 60)
  return spans
}
