import { CAMERAS } from './companionApi.ts'
import type { Camera, ClipTiming, RouteClip, RouteEvent } from './companionApi'

const ESTIMATED_SECONDS = 60
const GAP_TOLERANCE = .15

export type TimelineSegment = {
  clip: RouteClip; start: number; end: number; timing?: ClipTiming; estimated: boolean
}
export type DriveEvent = RouteEvent & { number: number }
export type DriveTimeline = { segments: TimelineSegment[]; events: DriveEvent[]; duration: number; estimated: boolean }
type Span = { start: number; end: number }

function recordedWindow(timing?: ClipTiming) {
  if (typeof timing?.startMs !== 'number' || typeof timing.endMs !== 'number' ||
      !Number.isSafeInteger(timing.startMs) || !Number.isSafeInteger(timing.endMs) ||
      timing.endMs <= timing.startMs || timing.endMs - timing.startMs > 180_000) return null
  return { start: timing.startMs, end: timing.endMs }
}

export function buildDriveTimeline(clips: RouteClip[], timing: ReadonlyMap<number, ClipTiming>): DriveTimeline {
  const anchor = clips.find(clip => recordedWindow(timing.get(clip.number)))
  const anchored = anchor ? recordedWindow(timing.get(anchor.number)) : null
  const origin = anchor && anchored ? anchored.start - anchor.number * ESTIMATED_SECONDS * 1000 : 0
  const segments: TimelineSegment[] = []
  let lastRecorded: { number: number; start: number } | undefined
  for (const clip of clips) {
    const index = timing.get(clip.number)
    const window = recordedWindow(index)
    const guess = lastRecorded ? lastRecorded.start + (clip.number - lastRecorded.number) * ESTIMATED_SECONDS :
      clip.number * ESTIMATED_SECONDS
    const time = window ? (window.start - origin) / 1000 : guess
    const previous = segments.at(-1)
    // Keep the inventory navigable if an old or damaged log jumps backwards.
    const estimated = !window || time < (previous?.start ?? 0)
    const start = estimated ? Math.max(previous?.end ?? 0, guess) : time
    const end = start + (window && !estimated ? (window.end - window.start) / 1000 : ESTIMATED_SECONDS)
    segments.push({ clip, start, end, timing: estimated ? undefined : index, estimated })
    if (!estimated) lastRecorded = { number: clip.number, start }
  }

  const events = segments.flatMap(segment => (segment.timing?.events ?? [])
    .filter(event => Number.isFinite(event.time) && event.time >= 0 && event.time <= segment.end - segment.start)
    .map(event => ({ ...event, number: segment.clip.number, time: segment.start + event.time })))
    .sort((left, right) => left.time - right.time)
  return { segments, events, duration: segments.at(-1)?.end ?? 0,
    estimated: !anchor || anchor.number > 0 || segments.some(segment => segment.estimated) }
}

export function cameraWindow(segment: TimelineSegment, camera: Camera): Span {
  const recorded = recordedWindow(segment.timing)
  const bounds = segment.timing?.cameras?.[camera]
  if (!recorded || !bounds || !Number.isSafeInteger(bounds[0]) || !Number.isSafeInteger(bounds[1]) || bounds[1] <= bounds[0]) {
    return { start: segment.start, end: segment.end }
  }
  return { start: segment.start + (bounds[0] - recorded.start) / 1000,
    end: segment.start + (bounds[1] - recorded.start) / 1000 }
}

export function timelineGaps(timeline: DriveTimeline, video: boolean, camera: Camera = 'lq'): Span[] {
  const gaps: Span[] = []
  let cursor = 0
  for (const segment of timeline.segments) {
    if (video && !segment.clip.cameras.includes(camera)) continue
    const window = video ? cameraWindow(segment, camera) : segment
    if (window.start - cursor > GAP_TOLERANCE) gaps.push({ start: cursor, end: window.start })
    cursor = Math.max(cursor, window.end)
  }
  if (timeline.duration - cursor > GAP_TOLERANCE) gaps.push({ start: cursor, end: timeline.duration })
  return gaps
}

export function findDriveSeek(timeline: DriveTimeline, seconds: number, video: boolean, camera: Camera = 'lq') {
  for (let i = timeline.segments.length - 1; i >= 0; i--) {
    const segment = timeline.segments[i]
    if (video && !segment.clip.cameras.includes(camera)) continue
    const window = video ? cameraWindow(segment, camera) : segment
    if (seconds < window.start && window.start - seconds > GAP_TOLERANCE) continue
    if (seconds > window.end && seconds - window.end > GAP_TOLERANCE) continue
    return segment
  }
  return null
}

export function logCamera(clip: RouteClip | undefined, preferred: Camera): Camera {
  if (clip?.cameras.includes(preferred)) return preferred
  return CAMERAS.find(camera => clip?.cameras.includes(camera)) ?? 'lq'
}

export function playbackPosition(timeline: DriveTimeline, seconds: number, source: 'logs' | 'video', preferred: Camera) {
  const segment = findDriveSeek(timeline, seconds, source === 'video', preferred)
  if (!segment) return null
  const camera = source === 'video' ? preferred : logCamera(segment.clip, preferred)
  const { start, end } = cameraWindow(segment, camera)
  return { segment, camera, time: Math.max(0, Math.min(seconds - start, end - start)) }
}

const SEVERITY: Record<RouteEvent['kind'], number> = { disengagement: 5, alert: 4, tag: 3, laneChange: 2, stop: 1 }

/** Events closer than `reach` seconds share one pin, colored by the most serious kind among them. */
export function clusterEvents(events: RouteEvent[], reach: number) {
  const pins: { time: number; kind: RouteEvent['kind']; events: RouteEvent[] }[] = []
  for (const event of [...events].sort((a, b) => a.time - b.time)) {
    const last = pins.at(-1)
    if (last && event.time - last.events.at(-1)!.time <= reach) {
      last.events.push(event)
      if (SEVERITY[event.kind] > SEVERITY[last.kind]) last.kind = event.kind
    } else {
      pins.push({ time: event.time, kind: event.kind, events: [event] })
    }
  }
  return pins
}
