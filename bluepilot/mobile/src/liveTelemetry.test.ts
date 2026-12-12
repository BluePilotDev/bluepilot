import assert from 'node:assert/strict'
import { test } from 'node:test'
import { freshLiveReading, parseLiveSnapshot } from './liveTelemetry.ts'

test('validates live replies and expires individual signals using sample age and trip time', () => {
  const raw = {
    v: 1, q: 7, t: 33_000, m: true,
    c: [10, 1250, 840], s: [15, 2], l: [450, 256, -120],
    r: [300, [50, 100, 140, 180, 260, 367, null, null], null, [-10000, -10000, null, null, null, null, null, null]],
  }
  const frame = parseLiveSnapshot(raw, 7)
  assert.deepEqual(freshLiveReading(frame, 49).reading?.lead, { distanceM: 25.6, offsetM: -1.2 })
  const settled = freshLiveReading(frame, 70)
  assert.equal(settled.expiresIn, 130)
  assert.equal(settled.reading?.lead, undefined)
  assert.equal(settled.reading?.vehicle?.speedMps, 12.5)
  assert.equal(settled.reading?.road?.path[5], 3.67)
  assert.equal(freshLiveReading(frame, 240).reading?.road, undefined)
  assert.equal(freshLiveReading(frame, 490).reading, null)
  assert.throws(() => parseLiveSnapshot(raw, 8))
  assert.throws(() => parseLiveSnapshot({ ...raw, s: [500, 2] }, 7))
  assert.throws(() => parseLiveSnapshot({ ...raw, r: [20, [0], null, null] }, 7))
})
