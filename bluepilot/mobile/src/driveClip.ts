import type { Camera, ClipPart, ClipRange, ClipTelemetry } from './companionApi'
import { ACTIVITY_TRACKS, sliceClipTelemetry } from './clipRange.ts'
import { sliceScene } from './routeScene.ts'
import { cameraWindow } from './routeTimeline.ts'
import type { DriveTimeline, TimelineSegment } from './routeTimeline'

export const ROAD_FPS = 20
export const MAX_EXPORT_FRAMES = 1200
export const MAX_EXPORT_CLIPS = 4
const JOIN_TOLERANCE = .15
const FULL_SEGMENT_FRAMES = 1200

type CameraClip = { segment: TimelineSegment; start: number; end: number; offset: number; frames: number }

export function contiguousCameraClips(drive: DriveTimeline, selected: number | null, camera: Camera, singleClip = false) {
  let group: CameraClip[] = []
  const groups: CameraClip[][] = []
  for (const segment of drive.segments) {
    const frames = segment.timing?.cameraFrames?.[camera] ?? (camera === 'lq' ? segment.timing?.roadFrames : undefined)
    if (!segment.clip.cameras.includes(camera) || !frames || !Number.isInteger(frames) || frames < 1 ||
        (camera === 'lq' ? frames >= 2048 : frames > FULL_SEGMENT_FRAMES)) {
      group = []
      continue
    }
    const prior = group.at(-1)
    const window = cameraWindow(segment, camera)
    const consecutive = !singleClip && prior && segment.clip.number === prior.segment.clip.number + 1 &&
      Math.abs(window.start - prior.end) <= JOIN_TOLERANCE && (camera === 'lq' || prior.frames === FULL_SEGMENT_FRAMES)
    if (!consecutive) {
      group = []
      groups.push(group)
    }
    group.push({ segment, ...window, offset: consecutive ? prior.offset + prior.frames : 0, frames })
  }
  return groups.find(items => items.some(item => item.segment.clip.number === selected)) ?? []
}

export function clipParts(group: CameraClip[], range: ClipRange): ClipPart[] {
  const start = Math.round(range.start * ROAD_FPS)
  const end = Math.round(range.end * ROAD_FPS)
  return group.flatMap(({ segment, offset, frames }) => {
    const left = Math.max(0, start - offset)
    const right = Math.min(frames, end - offset)
    return left < right ? [{ number: segment.clip.number, startFrame: left, endFrame: right }] : []
  })
}

export function timelineTimeForTrim(group: CameraClip[], seconds: number) {
  const frame = Math.round(seconds * ROAD_FPS)
  const item = group.find(({ offset, frames }) => frame < offset + frames) ?? group.at(-1)
  return item ? item.start + (frame - item.offset) / ROAD_FPS : 0
}

export function trimTimeForTimeline(group: CameraClip[], number: number, driveTime: number) {
  const item = group.find(({ segment }) => segment.clip.number === number)
  if (!item) return 0
  const local = Math.max(0, Math.min(item.frames, Math.round((driveTime - item.start) * ROAD_FPS)))
  return (item.offset + local) / ROAD_FPS
}

export function joinClipTelemetry(parts: ClipPart[], logs: ReadonlyMap<number, ClipTelemetry>): ClipTelemetry {
  const joined: ClipTelemetry = { duration: 0, points: [], events: [] }
  const activity: NonNullable<ClipTelemetry['activity']> = {}
  let frames = 0
  for (const part of parts) {
    const log = logs.get(part.number)
    const delta = frames / ROAD_FPS
    const cut = log && sliceClipTelemetry(log, { start: part.startFrame / ROAD_FPS, end: part.endFrame / ROAD_FPS })
    if (cut) {
      joined.points.push(...cut.points.map(point => ({ ...point, time: point.time + delta })))
      joined.events.push(...cut.events.map(event => ({ ...event, time: event.time + delta })))
      if (cut.scene) (joined.scene ??= []).push(...sliceScene(cut.scene, 0, Infinity, -delta)!)
      if (cut.leads) (joined.leads ??= []).push(...sliceScene(cut.leads, 0, Infinity, -delta)!)
      if (cut.hud) (joined.hud ??= []).push(...sliceScene(cut.hud, 0, Infinity, -delta)!)
    }
    for (const key of ACTIVITY_TRACKS) {
      const changes = cut?.activity?.[key]
      const track = activity[key]
      if (changes?.length) {
        const target = activity[key] ??= delta > 0 ? [[0, null]] : []
        for (const [time, state] of changes) {
          if (target.at(-1)?.[1] !== state) target.push([time + delta, state])
        }
      } else if (track?.length && track.at(-1)?.[1] !== null) {
        track.push([delta, null])
      }
    }
    frames += part.endFrame - part.startFrame
  }
  joined.duration = frames / ROAD_FPS
  if (Object.keys(activity).length) joined.activity = activity
  return joined
}
