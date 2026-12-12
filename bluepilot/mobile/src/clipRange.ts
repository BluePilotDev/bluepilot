import type { ActivityChange, ClipRange, ClipTelemetry } from './companionApi'
import { sliceScene } from './routeScene.ts'

export const ACTIVITY_TRACKS = ['driver', 'assist'] as const

export function sliceClipTelemetry(telemetry: ClipTelemetry, { start, end }: ClipRange): ClipTelemetry {
  const within = (sample: { time: number }) => sample.time >= start && sample.time < end
  const activity: ClipTelemetry['activity'] = {}
  const observedEnd = Math.min(end, telemetry.duration)
  for (const key of ACTIVITY_TRACKS) {
    const track = telemetry.activity?.[key]
    if (!track?.length || start >= observedEnd) continue
    const changes: ActivityChange[] = [[0, track.filter(([time]) => time <= start).at(-1)?.[1] ?? null]]
    for (const [time, state] of track) if (time > start && time < observedEnd) changes.push([time - start, state])
    if (observedEnd < end && changes.at(-1)?.[1] !== null) changes.push([observedEnd - start, null])
    activity[key] = changes
  }
  return {
    duration: end - start,
    points: telemetry.points.filter(within).map(point => ({ ...point, time: point.time - start })),
    events: telemetry.events.filter(within).map(event => ({ ...event, time: event.time - start })),
    ...(telemetry.activity ? { activity } : {}),
    ...(telemetry.scene ? { scene: sliceScene(telemetry.scene, start, end) } : {}),
    ...(telemetry.leads ? { leads: sliceScene(telemetry.leads, start, end) } : {}),
    ...(telemetry.hud ? { hud: sliceScene(telemetry.hud, start, end) } : {}),
  }
}

export function rangeAroundPlayhead(duration: number, time: number, units = 8, limit = 511) {
  const last = Math.min(limit, Math.floor(duration * units + 1e-7))
  const length = Math.min(last, 15 * units)
  const at = Math.max(0, Math.min(last, Math.round(time * units)))
  const start = Math.max(0, Math.min(at - 5 * units, last - length))
  return { start, end: start + length, last }
}
