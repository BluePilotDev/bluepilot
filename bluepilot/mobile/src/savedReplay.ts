import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, utf8ToBytes } from '@noble/hashes/utils.js'
import type { Camera, RouteEvent } from './companionApi'
import type { SavedClip } from './downloads'

const ESTIMATED_SECONDS = 60
const GAP_TOLERANCE = .15
export const PORTABLE_RECORDING_ID = /^portable-[0-9a-f]{32}$/

export type SavedRecording = {
  device: string; route: string; last: number
  clock?: { firstMs: number; endMs: number; originMs?: number; driveEndMs?: number }
}
type Span = { start: number; end: number }
export type SavedWindow = Span & { clip: SavedClip }

export function savedCamera(clip: SavedClip): Camera {
  return clip.span?.camera ?? clip.camera ?? 'lq'
}

export function readSavedRecording(value: SavedRecording | undefined): SavedRecording | undefined {
  if (!value || typeof value.device !== 'string' || !value.device || value.device.length > 128 ||
      typeof value.route !== 'string' || !value.route || value.route.length > 128 ||
      !Number.isInteger(value.last) || value.last < 0 || value.last > 99999) return undefined
  const { clock } = value
  const timed = clock && Number.isSafeInteger(clock.firstMs) && Number.isSafeInteger(clock.endMs) &&
    clock.firstMs >= 0 && clock.endMs > clock.firstMs && clock.endMs - clock.firstMs <= 180_000
  const originMs = timed && clock.originMs !== undefined && Number.isSafeInteger(clock.originMs) &&
    clock.originMs >= 0 && clock.originMs <= clock.firstMs ? clock.originMs : undefined
  const driveEndMs = timed && clock.driveEndMs !== undefined && Number.isSafeInteger(clock.driveEndMs) &&
    clock.driveEndMs >= clock.firstMs && clock.driveEndMs - (originMs ?? clock.firstMs) < 7 * 86_400_000 ? clock.driveEndMs : undefined
  return { device: value.device, route: value.route, last: value.last,
    clock: timed ? { firstMs: clock.firstMs, endMs: clock.endMs, originMs, driveEndMs } : undefined }
}

function portableId(value: string, field: 'device' | 'route') {
  return PORTABLE_RECORDING_ID.test(value) ? value :
    'portable-' + bytesToHex(sha256(utf8ToBytes(`BluePilot clip ${field}\0${value}`)).subarray(0, 16))
}

export function portableRecording(recording: SavedRecording): SavedRecording {
  return { ...recording, device: portableId(recording.device, 'device'), route: portableId(recording.route, 'route') }
}

export function savedDriveKey(clip: SavedClip) {
  if (!clip.recording || clip.range || clip.span) return null
  const { device, route } = portableRecording(clip.recording)
  return JSON.stringify([device, route])
}

export function buildSavedReplay(clips: SavedClip[], selected: SavedClip, durations: ReadonlyMap<string, number>) {
  const key = savedDriveKey(selected)
  const camera = savedCamera(selected)
  const allTracks = key ? clips.filter(clip => savedDriveKey(clip) === key) : [selected]
  const byNumber = new Map<number, SavedClip>()
  for (const clip of allTracks) {
    if (savedCamera(clip) !== camera) continue
    const before = byNumber.get(clip.number)
    if (!before || (!before.recording?.clock && clip.recording?.clock)) byNumber.set(clip.number, clip)
  }
  byNumber.set(selected.number, selected)
  const track = [...byNumber.values()].sort((a, b) => a.number - b.number)
  const firstClock = [...allTracks].sort((a, b) => a.number - b.number).find(clip => clip.recording?.clock)
  const knownOrigin = allTracks.find(clip => clip.recording?.clock?.originMs !== undefined)?.recording?.clock?.originMs
  const reference = firstClock?.recording?.clock?.firstMs
  const originMs = knownOrigin ?? (reference !== undefined && firstClock ? reference - firstClock.number * ESTIMATED_SECONDS * 1000 : 0)
  const windows: SavedWindow[] = []
  const gaps: Span[] = []
  const events: RouteEvent[] = []
  let estimated = knownOrigin === undefined
  let anchor: { number: number; start: number } | undefined
  let cursor = 0
  for (const clip of track) {
    const clock = clip.recording?.clock
    const fallback = anchor ? anchor.start + (clip.number - anchor.number) * ESTIMATED_SECONDS : clip.number * ESTIMATED_SECONDS
    const exact = clock ? (clock.firstMs - originMs) / 1000 : undefined
    const valid = exact !== undefined && exact >= 0 && exact >= (windows.at(-1)?.start ?? 0)
    const start = valid ? exact : Math.max(cursor, fallback)
    const length = durations.get(clip.id) ?? (clock && (clock.endMs - clock.firstMs) / 1000) ??
      (clip.telemetry.duration > 0 ? clip.telemetry.duration : ESTIMATED_SECONDS)
    const end = start + length
    if (valid) anchor = { number: clip.number, start }
    else estimated = true
    if (start - cursor > GAP_TOLERANCE) gaps.push({ start: cursor, end: start })
    cursor = Math.max(cursor, end)
    windows.push({ clip, start, end })
    for (const event of clip.telemetry.events) {
      if (Number.isFinite(event.time) && event.time >= 0 && event.time <= length) events.push({ ...event, time: start + event.time })
    }
  }
  const recordedEnd = allTracks.reduce((end, clip) => Math.max(end, clip.recording?.clock?.driveEndMs ?? 0), 0)
  const recordingLast = allTracks.reduce((last, clip) => Math.max(last, clip.recording?.last ?? clip.number), 0)
  let duration = cursor
  if (recordedEnd > 0) duration = Math.max(duration, (recordedEnd - originMs) / 1000)
  else if (recordingLast > (track.at(-1)?.number ?? 0)) {
    const last = windows.at(-1)
    if (last) duration = Math.max(duration, last.start + (recordingLast - last.clip.number + 1) * ESTIMATED_SECONDS)
    estimated = true
  }
  if (duration - cursor > GAP_TOLERANCE) gaps.push({ start: cursor, end: duration })
  return { windows, gaps, events: events.sort((a, b) => a.time - b.time), duration, estimated,
    cameras: [...new Set(allTracks.map(savedCamera))] }
}

export function savedWindowAt(windows: SavedWindow[], seconds: number) {
  for (let index = windows.length - 1; index >= 0; index--) {
    const window = windows[index]
    if (seconds >= window.start && seconds <= window.end) return window
  }
}
