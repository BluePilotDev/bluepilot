import assert from 'node:assert/strict'
import { test } from 'node:test'
import type { ClipTelemetry, ClipTiming, RouteClip } from './companionApi'
import { clipParts, contiguousCameraClips, joinClipTelemetry, timelineTimeForTrim } from './driveClip.ts'
import { buildDriveTimeline } from './routeTimeline.ts'

const clips: RouteClip[] = [0, 1, 3].map(number => ({ number, cameras: ['lq'] }))
const timing = new Map<number, ClipTiming>(clips.map(({ number }) => {
  const startMs = 100_000 + number * 60_000
  return [number, { number, startMs, endMs: startMs + 60_000, roadFrames: 1200, cameras: { lq: [startMs, startMs + 60_000] } }]
}))

test('uses frame-precise parts from both sides of a join and stops before a missing clip', () => {
  const drive = buildDriveTimeline(clips, timing)
  const group = contiguousCameraClips(drive, 0, 'lq')
  assert.equal(group.length, 2)
  assert.deepEqual(clipParts(group, { start: 57.85, end: 62.25 }), [
    { number: 0, startFrame: 1157, endFrame: 1200 }, { number: 1, startFrame: 0, endFrame: 45 },
  ])
  assert.equal(timelineTimeForTrim(group, 62.25), 62.25)
  assert.equal(contiguousCameraClips(drive, 3, 'lq').length, 1)
})

test('chooses the original camera clock and stops at missing footage or short intermediate segments', () => {
  const originalClips: RouteClip[] = [
    { number: 0, cameras: ['lq', 'wide'] }, { number: 1, cameras: ['lq', 'wide'] },
    { number: 2, cameras: ['lq', 'wide'] }, { number: 3, cameras: ['lq'] },
  ]
  const original = new Map<number, ClipTiming>([
    [0, { number: 0, startMs: 0, endMs: 60_000, cameraFrames: { wide: 1200 }, cameras: { wide: [25, 60_025] } }],
    [1, { number: 1, startMs: 60_000, endMs: 100_000, cameraFrames: { wide: 800 }, cameras: { wide: [60_025, 100_025] } }],
    [2, { number: 2, startMs: 100_000, endMs: 160_000, cameraFrames: { wide: 1200 }, cameras: { wide: [100_025, 160_025] } }],
  ])
  const drive = buildDriveTimeline(originalClips, original)
  const group = contiguousCameraClips(drive, 0, 'wide')
  assert.equal(group.length, 2)
  assert.equal(timelineTimeForTrim(group, 0), .025)
  assert.equal(contiguousCameraClips(drive, 0, 'wide', true).length, 1)
  assert.equal(contiguousCameraClips(drive, 2, 'wide').length, 1)
  assert.deepEqual(contiguousCameraClips(drive, 3, 'wide'), [])
})

test('events and log samples after the join use the number of video frames actually exported', () => {
  const parts = [{ number: 0, startFrame: 1180, endFrame: 1200 }, { number: 1, startFrame: 0, endFrame: 60 }]
  const logs = new Map([
    [0, { duration: 60, events: [], points: [{ time: 30, speedMps: 10 }, { time: 59.5, speedMps: 20 }] }],
    [1, { duration: 60, events: [{ time: 0.2, kind: 'tag' as const, name: 'Driver bookmark' }], points: [{ time: 1, speedMps: 25 }] }],
  ])
  assert.deepEqual(joinClipTelemetry(parts, logs), {
    duration: 4, events: [{ time: 1.2, kind: 'tag', name: 'Driver bookmark' }],
    points: [{ time: 0.5, speedMps: 20 }, { time: 2, speedMps: 25 }],
  })
  assert.deepEqual(joinClipTelemetry(parts, new Map()), { duration: 4, points: [], events: [] })
})

test('an exported clip leaves activity unknown where a joined segment has no log', () => {
  const parts = [0, 1, 2].map(number => ({ number, startFrame: 10, endFrame: 30 }))
  const log: ClipTelemetry = { duration: 60, points: [], events: [], activity: { driver: [[0, 1], [.75, 2]] } }
  const result = joinClipTelemetry(parts, new Map([[0, log], [2, log]]))
  assert.deepEqual(result.activity, { driver: [[0, 1], [.25, 2], [1, null], [2, 1], [2.25, 2]] })
})
