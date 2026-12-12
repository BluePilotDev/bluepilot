import assert from 'node:assert/strict'
import { test } from 'node:test'
import type { ClipInfo } from './downloads'
import { embedClipTimeline, extractClipTimeline, MAX_PORTABLE_BYTES } from './portableClip.ts'

function box(type: string, bytes: number, size = bytes + 8) {
  const box = Buffer.alloc(bytes + 8)
  box.writeUInt32BE(size)
  box.write(type, 4)
  return box
}

const video = Buffer.concat([box('ftyp', 8), box('moov', 8), box('mdat', 16)])
const info: ClipInfo = {
  timestamp: '2026-01-01T00:00:00', metric: true, number: 3, camera: 'front',
  telemetry: {
    duration: 2, startMs: 10_000,
    points: [{ time: 0.25, speedMps: 11.2, position: [1, 2], engaged: true, steeringDeg: 3.1, gasPressed: true }],
    events: [{ time: 0.5, name: 'userBookmark', kind: 'tag' },
      { time: 1, name: 'Lane change left', kind: 'laneChange', detail: 'Completed' },
      { time: 1.5, name: 'Stopped', kind: 'stop', detail: 'for 12 s' }],
    activity: { driver: [[0, null], [0.1, 5]], assist: [[0, 1]] },
  },
  recording: { device: 'device-id-private', route: 'route-id-private', last: 5,
    clock: { firstMs: 10_000, endMs: 12_000, originMs: 0, driveEndMs: 22_000 } },
  export: { device: 'device-id-private', id: 2, created: 1234 },
}

test('portable MP4s preserve video bytes, activity, GPS and clip timing without carrying device receipts', () => {
  const packed = embedClipTimeline(video, info)
  const decoded = extractClipTimeline(packed)
  assert.deepEqual(Buffer.from(decoded.video), video)
  assert.deepEqual(decoded.info.telemetry, info.telemetry)
  assert.deepEqual(decoded.info.recording?.clock, info.recording?.clock)
  assert.equal(decoded.info.camera, 'front')
  assert.equal(decoded.info.export, undefined)
  assert(!Buffer.from(packed).includes('device-id-private'))
  assert(!Buffer.from(packed).includes('route-id-private'))

  const later = extractClipTimeline(embedClipTimeline(video, { ...info, number: 4 })).info
  assert.equal(later.recording?.device, decoded.info.recording?.device)
  assert.equal(later.recording?.route, decoded.info.recording?.route)
  assert.deepEqual(embedClipTimeline(decoded.video, decoded.info), packed)
})

test('portable MP4s keep trimmed camera and overlay metadata', () => {
  const span = { last: 4, camera: 'lq', drivingOverlay: true } as const
  const decoded = extractClipTimeline(embedClipTimeline(video, { ...info, span, recording: undefined }))
  assert.deepEqual(decoded.info.span, span)
  assert.equal(decoded.info.recording, undefined)
})

test('portable MP4s keep the comma screen format', () => {
  const span = { last: 4, camera: 'lq', drivingOverlay: undefined, onroad: true } as const
  assert.deepEqual(extractClipTimeline(embedClipTimeline(video, { ...info, span, recording: undefined })).info.span, span)
})

test('rejects missing, truncated, oversized, and mismatched portable MP4 data', () => {
  assert.throws(() => extractClipTimeline(video), /Share with timeline/)
  const packed = embedClipTimeline(video, info)
  assert.throws(() => extractClipTimeline(packed.subarray(0, -1)), /complete MP4/)
  assert.throws(() => extractClipTimeline(new Uint8Array(MAX_PORTABLE_BYTES + 1)), /size limit/)
  packed[video.length - 1] = 5
  assert.throws(() => extractClipTimeline(packed), /does not match/)
})

test('normalizes an MP4 whose final media box extends to the end of the file', () => {
  const input = Buffer.concat([box('ftyp', 8), box('moov', 8), box('mdat', 16, 0)])
  const decoded = extractClipTimeline(embedClipTimeline(input, info))
  assert.deepEqual(Buffer.from(decoded.video), video)
  assert.equal(input.readUInt32BE(32), 0)
})
