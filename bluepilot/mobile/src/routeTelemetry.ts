import type { ClipTelemetry, Point } from './companionApi'

const MAX_SAMPLE_AGE = 2.5

export type TimedValue<T> = { time: number; value: T }

type Interval = { start: number; end: number }

const ACTIVITY_SIGNALS = [
  ['assist', 1, 'Driving assist', 'assist'],
  ['driver', 1, 'Brake', 'brake'],
  ['driver', 2, 'Accelerator', 'accelerator'],
  ['driver', 4, 'Steering input', 'steering'],
  ['driver', 8, 'Left signal', 'signal'],
  ['driver', 16, 'Right signal', 'signal'],
] as const

export function activityLanes(activity: ClipTelemetry['activity'], duration: number) {
  return ACTIVITY_SIGNALS.flatMap(([track, bit, label, color]) => {
    const changes = activity?.[track]
    if (!changes?.length) return []
    const transitions: { time: number; active: boolean | null }[] = []
    for (const [time, mask] of changes) {
      if (!Number.isFinite(time) || time < 0 || time >= duration || time < (transitions.at(-1)?.time ?? 0)) continue
      const active = mask === null ? null : Boolean(mask & bit)
      if (active !== transitions.at(-1)?.active) transitions.push({ time, active })
    }
    if (!transitions.length) return []
    if (transitions[0].time > 0) transitions.unshift({ time: 0, active: null })
    return [{ label, color, transitions, intervals: transitions.map(({ time, active }, index) =>
      ({ start: time, end: transitions[index + 1]?.time ?? duration, active })) }]
  })
}

export function observedIntervals<T>(series: TimedValue<T>[], duration: number) {
  return series.slice(0, -1).flatMap((sample, index) => {
    const end = Math.min(duration, series[index + 1].time)
    return end > sample.time && end - sample.time <= MAX_SAMPLE_AGE ?
      [{ start: sample.time, end, value: sample.value, next: series[index + 1].value }] : []
  })
}

export function prepareTelemetry(points: Point[], duration: number) {
  const speed: TimedValue<number>[] = []
  const engagement: TimedValue<boolean>[] = []
  const position: TimedValue<[number, number]>[] = []
  const ordered = points.filter(point => Number.isFinite(point.time) && point.time >= 0 && point.time <= duration)
    .slice().sort((a, b) => a.time - b.time)
  for (const point of ordered) {
    const { time, speedMps, engaged } = point
    if (speedMps !== undefined && Number.isFinite(speedMps) && speedMps >= 0) speed.push({ time, value: speedMps })
    if (typeof engaged === 'boolean') engagement.push({ time, value: engaged })
    if (point.position && point.position.length === 2 &&
        Number.isFinite(point.position[0]) && Number.isFinite(point.position[1]) &&
        Math.abs(point.position[0]) <= 90 && Math.abs(point.position[1]) <= 180) {
      position.push({ time, value: point.position })
    }
  }
  const speedIntervals = observedIntervals(speed, duration)
  const engagementIntervals = observedIntervals(engagement, duration)
  const speedSeconds = speedIntervals.reduce((total, row) => total + row.end - row.start, 0)
  const average = speedSeconds ? speedIntervals.reduce((total, row) =>
    total + (row.value + row.next) / 2 * (row.end - row.start), 0) / speedSeconds : undefined
  const peak = speed.length ? speed.reduce((max, point) => Math.max(max, point.value), 0) : undefined
  const observed = engagementIntervals.reduce((total, row) => total + row.end - row.start, 0)
  const engaged = engagementIntervals.reduce((total, row) => total + (row.value ? row.end - row.start : 0), 0)
  return { speed, engagement, position, speedIntervals, engagementIntervals, average, peak, engaged, observed }
}

export function sampleAt<T extends { time: number }>(series: T[], seconds: number) {
  let low = 0
  let high = series.length
  while (low < high) {
    const mid = (low + high) >>> 1
    if (series[mid].time <= seconds) low = mid + 1
    else high = mid
  }
  return series[low - 1]
}

export function currentSample<T>(series: TimedValue<T>[], seconds: number) {
  const sample = sampleAt(series, seconds)
  return sample && seconds - sample.time <= MAX_SAMPLE_AGE ? sample : undefined
}

export function telemetryGaps(intervals: Interval[], duration: number) {
  const gaps: Interval[] = []
  let cursor = 0
  for (const interval of intervals) {
    if (interval.start > cursor) gaps.push({ start: cursor, end: interval.start })
    cursor = Math.max(cursor, interval.end)
  }
  if (cursor < duration) gaps.push({ start: cursor, end: duration })
  return gaps
}

export function clock(seconds: number) {
  const whole = Math.floor(Number.isFinite(seconds) ? Math.max(0, seconds) : 0)
  const hours = Math.floor(whole / 3600)
  const minutes = Math.floor(whole / 60) % 60
  const tail = String(whole % 60).padStart(2, '0')
  return hours ? `${hours}:${String(minutes).padStart(2, '0')}:${tail}` : `${minutes}:${tail}`
}

/** Merged intervals with assist engaged, from the clip's timed engagement samples. */
export function engagedSpans(points: Point[], duration: number): Interval[] {
  const spans: Interval[] = []
  for (const row of prepareTelemetry(points, duration).engagementIntervals) {
    if (!row.value) continue
    const last = spans.at(-1)
    if (last && row.start - last.end < .01) last.end = row.end
    else spans.push({ start: row.start, end: row.end })
  }
  return spans
}
