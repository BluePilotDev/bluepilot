import assert from 'node:assert/strict'
import { test } from 'node:test'
import type { ClipTiming, RouteClip, RouteEvent } from './companionApi'
import { buildDriveTimeline, cameraWindow, clusterEvents, findDriveSeek, playbackPosition, timelineGaps } from './routeTimeline.ts'

const clips: RouteClip[] = [{ number: 0, cameras: ['lq', 'driver'] }, { number: 1, cameras: [] }, { number: 3, cameras: ['lq'] }]
const index = new Map<number, ClipTiming>([
  [0, { number: 0, startMs: 100_000, endMs: 158_000, cameras: { lq: [100_000, 158_000], driver: [100_225, 157_950] } }],
  [1, { number: 1, startMs: 158_000, endMs: 218_000 }],
  [3, { number: 3, startMs: 280_500, endMs: 298_500, events: [{ time: 5.2, name: 'Driver bookmark', kind: 'tag' }] }],
])

test('uses the recorded clock, short final clip, and distinct per-camera offsets', () => {
  const drive = buildDriveTimeline(clips, index)
  assert.equal(drive.duration, 198.5)
  assert.equal(drive.estimated, false)
  assert.deepEqual(cameraWindow(drive.segments[0], 'driver'), { start: .225, end: 57.95 })
  assert.deepEqual(drive.events, [{ time: 185.7, name: 'Driver bookmark', kind: 'tag', number: 3 }])
  assert.equal(findDriveSeek(drive, drive.events[0].time, true)?.clip.number, 3)
  assert.equal(findDriveSeek(drive, 58, false)?.clip.number, 1)
})

test('distinguishes a missing route interval from a clip with logs and no road video', () => {
  const drive = buildDriveTimeline(clips, index)
  assert.deepEqual(timelineGaps(drive, false), [{ start: 118, end: 180.5 }])
  assert.deepEqual(timelineGaps(drive, true), [{ start: 58, end: 180.5 }])
  assert.equal(findDriveSeek(drive, 61, false)?.clip.number, 1)
  assert.equal(findDriveSeek(drive, 61, true), null)
  assert.equal(findDriveSeek(drive, 145, false), null)
})

test('labels the estimated route origin when earlier clips or their logs are gone', () => {
  const partial = buildDriveTimeline(clips.slice(1), new Map([[3, index.get(3)!]]))
  assert.equal(partial.estimated, true)
  assert.deepEqual(partial.segments.map(({ start, end }) => [start, end]), [[60, 120], [180, 198]])
  assert.equal(findDriveSeek(partial, 24, false), null)
})

test('video seek and gaps use the selected camera clock and missing tracks', () => {
  const cameraClips: RouteClip[] = [{ number: 0, cameras: ['lq', 'wide'] }, { number: 1, cameras: ['lq'] }]
  const cameraIndex = new Map<number, ClipTiming>([
    [0, { number: 0, startMs: 1000, endMs: 61000, cameras: { lq: [1000, 61000], wide: [1500, 60500] } }],
    [1, { number: 1, startMs: 61000, endMs: 65000 }],
  ])
  const drive = buildDriveTimeline(cameraClips, cameraIndex)
  assert.deepEqual(timelineGaps(drive, true, 'wide'), [{ start: 0, end: .5 }, { start: 59.5, end: 64 }])
  assert.equal(findDriveSeek(drive, .2, true, 'wide'), null)
  assert.equal(findDriveSeek(drive, .7, true, 'wide')?.clip.number, 0)
  assert.equal(findDriveSeek(drive, 62, true, 'wide'), null)
  assert.equal(findDriveSeek(drive, 62, true, 'lq')?.clip.number, 1)
})

test('switching from a camera gap finds the logs at the same drive time', () => {
  const drive = buildDriveTimeline(clips, index)
  assert.equal(playbackPosition(drive, 61, 'video', 'driver'), null)
  const logs = playbackPosition(drive, 61, 'logs', 'driver')
  assert.equal(logs?.segment.clip.number, 1)
  assert.equal(logs?.time, 3)
  assert.equal(playbackPosition(drive, 145, 'logs', 'driver'), null)
})

test('switching cameras maps one drive time to each recorded frame clock', () => {
  const drive = buildDriveTimeline(clips, index)
  assert.equal(playbackPosition(drive, 10, 'video', 'driver')?.time, 9.775)
  assert.equal(playbackPosition(drive, 10, 'video', 'lq')?.time, 10)
  assert.equal(playbackPosition(drive, 185, 'logs', 'driver')?.camera, 'lq')
})

test('clusterEvents merges nearby events and keeps the most serious kind', () => {
  const event = (time: number, kind: RouteEvent['kind']) => ({ time, kind, name: kind })
  const pins = clusterEvents([event(40, 'tag'), event(10, 'alert'), event(12, 'disengagement'), event(13, 'alert')], 5)
  assert.deepEqual(pins.map(pin => [pin.time, pin.kind, pin.events.length]), [[10, 'disengagement', 3], [40, 'tag', 1]])
})
