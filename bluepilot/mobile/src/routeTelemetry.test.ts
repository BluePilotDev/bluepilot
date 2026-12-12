import assert from 'node:assert/strict'
import test from 'node:test'
import { activityLanes, clock, currentSample, prepareTelemetry, sampleAt, telemetryGaps } from './routeTelemetry.ts'
import * as routeTelemetry from './routeTelemetry.ts'

test('clip metrics count observed intervals and leave a recording gap unfilled', () => {
  const result = prepareTelemetry([
    { time: 7, speedMps: 20, engaged: false },
    { time: 1, speedMps: 10, engaged: true },
    { time: 2, speedMps: 14, engaged: false },
    { time: 8, speedMps: 24, engaged: false },
    { time: 14, speedMps: 100, engaged: true },
  ], 12)
  assert.equal(result.average, 17)
  assert.equal(result.peak, 24)
  assert.equal(result.observed, 2)
  assert.equal(result.engaged, 1)
  assert.deepEqual(telemetryGaps(result.speedIntervals, 12), [
    { start: 0, end: 1 }, { start: 2, end: 7 }, { start: 8, end: 12 },
  ])
})

test('the playhead reports no speed, position, or engagement when samples are absent or stale', () => {
  const result = prepareTelemetry([
    { time: 3, speedMps: 12, position: [38, -80], engaged: true },
    { time: 4, speedMps: -10, position: [95, 45], engaged: false },
    { time: 12, speedMps: 19, position: [38, -79] },
  ], 40)
  assert.equal(result.speed.length, 2)
  assert.equal(result.position.length, 2)
  assert.equal(currentSample(result.speed, 2), undefined)
  assert.equal(currentSample(result.speed, 3.1)?.value, 12)
  assert.equal(currentSample(result.position, 6), undefined)
  assert.equal(currentSample(result.engagement, 12), undefined)
  assert.equal(clock(3605.9), '1:00:05')
})

test('a trimmed copy keeps only its log samples and tags and rebases them to video time', async () => {
  const { sliceClipTelemetry } = await import('./clipRange.ts')
  const result = sliceClipTelemetry({
    duration: 60,
    points: [{ time: 0 }, { time: 15, speedMps: 8 }, { time: 20 }],
    events: [{ time: 17.25, kind: 'tag', name: 'Driver bookmark' }, { time: 45, kind: 'alert', name: 'Alert' }],
    activity: { driver: [[0, 0], [14, 1], [15, 0], [17.25, null], [20, 4]] },
  }, { start: 14.5, end: 20 })
  assert.deepEqual(result, {
    duration: 5.5,
    points: [{ time: .5, speedMps: 8 }],
    events: [{ time: 2.75, kind: 'tag', name: 'Driver bookmark' }],
    activity: { driver: [[0, 1], [.5, 0], [2.75, null]] },
  })
  assert.deepEqual(sliceClipTelemetry({ duration: 2, points: [], events: [], activity: { driver: [[0, 1]] } },
    { start: 1, end: 3 }).activity, { driver: [[0, 1], [1, null]] })
})

test('activity lanes distinguish recorded Off from gaps and retain subsecond transitions', () => {
  const [assist, brake, accelerator] = activityLanes({
    driver: [[0, 0], [.2, 1], [.4, 0], [.6, null], [1, 2]],
    assist: [[.45, 1], [.55, 0]],
  }, 1.5)
  assert.equal(sampleAt(brake.transitions, .199)?.active, false)
  assert.equal(sampleAt(brake.transitions, .2)?.active, true)
  assert.equal(sampleAt(brake.transitions, .65)?.active, null)
  assert.equal(sampleAt(assist.transitions, .1)?.active, null)
  assert.deepEqual(accelerator.intervals, [
    { start: 0, end: .6, active: false }, { start: .6, end: 1, active: null }, { start: 1, end: 1.5, active: true },
  ])
  assert.deepEqual(activityLanes(undefined, 1.5), [])
})

test('a new trim starts around the selected event and stays inside the available footage', async () => {
  const { rangeAroundPlayhead } = await import('./clipRange.ts')
  assert.deepEqual(rangeAroundPlayhead(60, 31.5), { start: 212, end: 332, last: 480 })
  assert.deepEqual(rangeAroundPlayhead(60, 58), { start: 360, end: 480, last: 480 })
  assert.deepEqual(rangeAroundPlayhead(6, 2), { start: 0, end: 48, last: 48 })
})

test('engaged spans merge consecutive engaged samples and stop at gaps', () => {
  const { engagedSpans } = routeTelemetry
  assert.deepEqual(engagedSpans([
    { time: 0, engaged: false }, { time: 1, engaged: true }, { time: 2, engaged: true }, { time: 3, engaged: false },
    { time: 10, engaged: true }, { time: 11, engaged: true },
  ], 12), [{ start: 1, end: 3 }, { start: 10, end: 11 }])
})
