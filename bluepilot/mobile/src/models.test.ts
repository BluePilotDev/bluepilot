import assert from 'node:assert/strict'
import { test } from 'node:test'
import { parseModelPage, parseModelsStatus } from './models.ts'

const model = { handle: 14, name: 'Example', group: 'Road', builtIn: false, favorite: true }

test('model catalog pages belong to the requested slot and continue at the actual offset', () => {
  const page = { revision: 1, slot: 'small', total: 2, items: [model], nextOffset: 1 }
  assert.deepEqual(parseModelPage(page, 'small', 0), page)
  assert.throws(() => parseModelPage(page, 'big', 0), /Unsupported/)
  assert.throws(() => parseModelPage({ ...page, nextOffset: 0 }, 'small', 0), /changed/)
  assert.throws(() => parseModelPage({ ...page, items: [model, model], nextOffset: null }, 'small', 0), /changed/)
})

test('model selection state keeps the exact catalog sync sequence and rejects unknown handle formats', () => {
  const slot = { selectedName: 'Example', selectedHandle: 14, origin: 'comma', sync: '9007199254740993' }
  const status = { revision: 1, busy: true, slots: { small: slot, big: { ...slot, selectedHandle: null, origin: 'JetLink' } } }
  assert.deepEqual(parseModelsStatus(status), status)
  assert.throws(() => parseModelsStatus({ ...status, slots: { ...status.slots, big: { ...slot, selectedHandle: 2 ** 24 } } }), /Unsupported/)
})
