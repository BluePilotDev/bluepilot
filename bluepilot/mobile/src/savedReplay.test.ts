import test from 'node:test'
import assert from 'node:assert/strict'
import type { Camera } from './companionApi'
import type { SavedClip } from './downloads'
import { buildSavedReplay, portableRecording, readSavedRecording, savedDriveKey, savedWindowAt } from './savedReplay.ts'

const origin = 30_000
const clipsStart = [0, 59.3, 120.1, 177.8, 250]

function saved(id: string, number: number, camera: Camera = 'lq', device = 'device-a'): SavedClip {
  const firstMs = origin + Math.round(clipsStart[number] * 1000) + (camera === 'lq' ? 0 : 200)
  return { id, number, camera, timestamp: '2026-12-07T14:58:26', metric: true,
    telemetry: { duration: 40, points: [], events: [{ time: 2, kind: 'tag', name: 'Driver bookmark' }] },
    recording: { device, route: 'drive-a', last: 4, clock: { firstMs, endMs: firstMs + 40_000, originMs: origin, driveEndMs: 285_000 } },
  }
}

test('keeps recorded timing, unavailable spans, camera selection, and event offsets on one saved drive clock', () => {
  const first = saved('first', 1)
  const next = saved('next', 2)
  const wide = saved('wide', 2, 'wide')
  const last = saved('last', 4)
  const clips = [last, next, first, wide, saved('another device', 0, 'lq', 'device-b')]
  const replay = buildSavedReplay(clips, first, new Map([[next.id, 36.4]]))
  assert.deepEqual(replay.windows.map(({ clip, start, end }) => [clip.id, start, end]),
    [['first', 59.3, 99.3], ['next', 120.1, 156.5], ['last', 250, 290]])
  assert.deepEqual(replay.gaps, [{ start: 0, end: 59.3 }, { start: 99.3, end: 120.1 }, { start: 156.5, end: 250 }])
  assert.deepEqual(replay.events.map(event => event.time), [61.3, 122.1, 252])
  assert.equal(replay.duration, 290)
  assert.equal(replay.estimated, false)
  assert.deepEqual(replay.cameras.sort(), ['lq', 'wide'])
  assert.equal(savedWindowAt(replay.windows, 177.5), undefined)
  const at = savedWindowAt(buildSavedReplay(clips, wide, new Map()).windows, 122.3)
  assert.equal(at?.clip.id, 'wide')
  assert.equal(at?.start, 120.3)
})

test('leaves legacy and trimmed files as standalone clips, and keeps a selected duplicate in the track', () => {
  const first = saved('a', 0)
  const duplicate = saved('b', 0)
  assert.equal(savedDriveKey({ ...first, recording: undefined }), null)
  assert.equal(savedDriveKey({ ...first, range: { start: 1, end: 2 } }), null)
  assert.equal(savedDriveKey({ ...first, span: { last: 1 } }), null)
  const windows = buildSavedReplay([first, duplicate, saved('c', 1)], duplicate, new Map()).windows
  assert.deepEqual(windows.map(window => window.clip.id), ['b', 'c'])
})

test('extends an existing offline drive with imported clips from the same original pairing', () => {
  const first = saved('downloaded', 0)
  const next = saved('imported', 1)
  const other = saved('other pairing', 2, 'lq', 'device-b')
  if (!next.recording || !other.recording) throw new Error('Missing fixture recording')
  next.recording = portableRecording(next.recording)
  other.recording = portableRecording(other.recording)
  assert.equal(savedDriveKey(first), savedDriveKey(next))
  assert.notEqual(savedDriveKey(first), savedDriveKey(other))
  const replay = buildSavedReplay([first, next, other], first, new Map())
  assert.deepEqual(replay.windows.map(window => window.clip.id), ['downloaded', 'imported'])
})

test('estimates missing timing without moving backwards or filling unsaved sections', () => {
  const first = { ...saved('late', 2), recording: { device: 'device-a', route: 'drive-a', last: 4 } }
  const next = { ...saved('later', 3), recording: { device: 'device-a', route: 'drive-a', last: 4 } }
  const replay = buildSavedReplay([first, next], first, new Map())
  assert.deepEqual(replay.gaps, [{ start: 0, end: 120 }, { start: 160, end: 180 }, { start: 220, end: 300 }])
  assert.equal(replay.estimated, true)
  assert.equal(readSavedRecording({ ...first.recording, clock: { firstMs: 4, endMs: 2 } })?.clock, undefined)
  assert.equal(readSavedRecording({ ...first.recording, last: -1 }), undefined)
})
