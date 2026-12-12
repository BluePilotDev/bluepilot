import assert from 'node:assert/strict'
import test from 'node:test'
import { advanceAcceleratorTrend, parseAcceleratorOverview } from './acceleratorOverview.ts'

const snapshot = parseAcceleratorOverview({
  revision: 1, source: 'jetlink', state: 'ready', connected: true, transport: 'usb', usbGeneration: 3,
  hostEpoch: 1, onDevice: 'Local', external: 'External', selectedExternal: null, progress: null,
  readings: { stamp: 1000, ageMs: 200, values: { temperature: 56, gpu: 0, missing: 999, power: Infinity } },
})

test('accelerator status reads supported metrics and rejects an invalid revision', () => {
  assert.deepEqual(snapshot.readings?.values, { temperature: 56, gpu: 0 })
  assert.throws(() => parseAcceleratorOverview({ ...snapshot, revision: 2 }))
})

test('accelerator trends deduplicate cached samples and reset after a host change or expiry', () => {
  const first = advanceAcceleratorTrend(null, snapshot, 1200, 100)
  assert.equal(first?.points.length, 1)
  assert.equal(advanceAcceleratorTrend(first, snapshot, 1500, 100), first)
  const second = { ...snapshot, readings: { ...snapshot.readings!, stamp: 2000 } }
  const history = advanceAcceleratorTrend(first, second, 2200, 100)
  assert.equal(history?.points.length, 2)
  assert.equal(advanceAcceleratorTrend(history, { ...second, hostEpoch: 2 }, 2400, 100)?.points.length, 1)
  assert.equal(advanceAcceleratorTrend(history, { ...second, connected: false }, 2400, 100), null)
  assert.equal(advanceAcceleratorTrend(history, snapshot, 9200, 8000), null)
})
