/** The recorded road for log playback: the comma's model path, lane lines and radar lead, on the Live view's grid. */
import type { RoadLine } from './liveTelemetry'

/** [seconds, path, left, right]: lateral offsets in cm at LIVE_DISTANCE_GRID, right positive; a lane is null when unsure. */
export type SceneSample = [number, RoadLine, RoadLine | null, RoadLine | null]
/** [seconds, [distance m, lateral m] or null when the lead was lost]. */
export type LeadSample = [number, [number, number] | null]

export type SceneFrame = {
  road: { path: RoadLine; left: RoadLine | null; right: RoadLine | null }
  lead: { distanceM: number; offsetM: number } | null
}

/** drivingModelData comes at 2 Hz in a qlog; past this gap the road is not drawn rather than guessed. */
const SCENE_GAP = 1.5
const LEAD_HOLD = 1

function lastAtOrBefore<T extends [number, ...unknown[]]>(samples: readonly T[], time: number) {
  let low = 0, high = samples.length - 1, found = -1
  while (low <= high) {
    const middle = (low + high) >> 1
    if (samples[middle][0] <= time) {
      found = middle
      low = middle + 1
    } else {
      high = middle - 1
    }
  }
  return found
}

const metres = (line: RoadLine | null) => line && line.map(value => value === null ? null : value / 100)

function blend(a: RoadLine | null, b: RoadLine | null, share: number): RoadLine | null {
  if (!a || !b) return share < .5 ? a : b
  return a.map((value, index) => {
    const next = b[index]
    return value === null || next === null ? (share < .5 ? value : next) : value + (next - value) * share
  })
}

/** The road at `time`, eased between the samples on either side of it; null where the recording has none. */
export function sceneAt(scene: readonly SceneSample[] | undefined, leads: readonly LeadSample[] | undefined, time: number): SceneFrame | null {
  if (!scene?.length) return null
  const index = lastAtOrBefore(scene, time)
  const before = scene[index] as SceneSample | undefined
  const after = scene[index + 1] as SceneSample | undefined
  let road: SceneFrame['road'] | null = null
  if (before && after && after[0] - before[0] <= SCENE_GAP) {
    const share = (time - before[0]) / (after[0] - before[0])
    road = { path: blend(before[1], after[1], share)!, left: blend(before[2], after[2], share), right: blend(before[3], after[3], share) }
  } else {
    const nearest = before && time - before[0] <= SCENE_GAP / 2 ? before : after && after[0] - time <= SCENE_GAP / 2 ? after : null
    if (nearest) road = { path: nearest[1], left: nearest[2], right: nearest[3] }
  }
  if (!road) return null
  let lead: SceneFrame['lead'] = null
  const leadIndex = leads?.length ? lastAtOrBefore(leads, time) : -1
  const seen = leadIndex >= 0 ? leads![leadIndex] : undefined
  if (seen?.[1] && time - seen[0] <= LEAD_HOLD) lead = { distanceM: seen[1][0], offsetM: seen[1][1] }
  return { road: { path: metres(road.path)!, left: metres(road.left), right: metres(road.right) }, lead }
}

/** The scene and leads of [start, end), shifted to start at 0. */
export function sliceScene<T extends [number, ...unknown[]]>(samples: readonly T[] | undefined, start: number, end: number, shift = start) {
  return samples?.filter(([time]) => time >= start && time < end).map(([time, ...rest]) => [time - shift, ...rest] as unknown as T)
}

/** [watching (camera policy), face, distracted, awareness %, yaw deg (driver's left +), pitch deg] */
export type DriverMonitoring = [number, number, number, number, number, number]
/** [seconds, wheel angle deg, set speed km/h, speed limit m/s, driver monitoring], nulls when the comma had none. */
export type HudSample = [number, number, number | null, number | null, DriverMonitoring | null]

export type HudFrame = {
  steeringDeg: number
  setKph: number | null
  limitMps: number | null
  driver: { watching: boolean; face: boolean; distracted: boolean; awareness: number; yaw: number; pitch: number } | null
}

const HUD_GAP = 1

/** The readouts at `time`: the wheel eased between samples, the rest from the latest sample. */
export function hudAt(hud: readonly HudSample[] | undefined, time: number): HudFrame | null {
  if (!hud?.length) return null
  const index = lastAtOrBefore(hud, time)
  const before = hud[index] as HudSample | undefined
  const after = hud[index + 1] as HudSample | undefined
  const sample = before && time - before[0] <= HUD_GAP ? before : after && after[0] - time <= HUD_GAP / 2 ? after : null
  if (!sample) return null
  const steeringDeg = before && after && after[0] - before[0] <= HUD_GAP
    ? before[1] + (after[1] - before[1]) * (time - before[0]) / (after[0] - before[0]) : sample[1]
  const dm = sample[4]
  return {
    steeringDeg, setKph: sample[2], limitMps: sample[3],
    driver: dm && { watching: dm[0] === 1, face: dm[1] === 1, distracted: dm[2] === 1, awareness: dm[3], yaw: dm[4], pitch: dm[5] },
  }
}
