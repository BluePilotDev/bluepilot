import assert from 'node:assert/strict'
import { test } from 'node:test'
import { canChangeMaps, mapsPhase, mapsReply, parseMapsStatus, parseRegionList, regionLabel, regionRequest } from './maps.ts'
import type { MapsStatus } from './maps.ts'
import { supportsMaps } from './protocol.ts'

const status: MapsStatus = {
  revision: 1, parked: true, version: 'v1.12.0', country: { code: 'US', title: 'United States' }, state: { code: 'OH', title: 'Ohio' },
  downloadedAt: 1_770_000_000.5, size: 524_288_000, deleting: false, downloading: false, progress: null,
  pending: false, failed: false, outdated: false,
}

test('map status is accepted only in the shape the comma sends', () => {
  assert.deepEqual(parseMapsStatus(status), status)
  assert.deepEqual(parseMapsStatus({ ...status, state: { code: 'All', title: 'All states' } }).state, { code: 'All', title: 'All states' })
  for (const change of [
    { revision: 2 }, { parked: 'yes' }, { failed: undefined }, { country: { code: 'usa', title: 'United States' } },
    { country: { code: 'DE', title: 'Germany' } }, { state: { code: 'Ohio', title: 'Ohio' } }, { downloadedAt: Number.NaN },
    { size: -1 }, { progress: { done: 13, total: 12 } }, { progress: { done: 0, total: 0 } }, { version: 'x'.repeat(65) },
  ]) assert.throws(() => parseMapsStatus({ ...status, ...change }), /Unsupported/, JSON.stringify(change))
})

test('a region request names a state only for the United States', () => {
  const decode = (bytes: Uint8Array) => JSON.parse(new TextDecoder().decode(bytes))
  assert.deepEqual(decode(regionRequest({ code: 'DE', title: 'Germany' }, null)), { country: 'DE', countryTitle: 'Germany' })
  assert.deepEqual(decode(regionRequest({ code: 'US', title: 'United States' }, { code: 'All', title: 'All states' })),
    { country: 'US', countryTitle: 'United States', state: 'All', stateTitle: 'All states' })
  assert.throws(() => regionRequest({ code: 'US', title: 'United States' }, null), /state/)
  assert.throws(() => regionRequest({ code: 'DE', title: 'Germany' }, { code: 'BY', title: 'Bavaria' }), /state/)
  assert.throws(() => regionRequest({ code: 'DE', title: 'x'.repeat(65) }, null), /country/)
  const longest = regionRequest({ code: 'US', title: 'x'.repeat(64) }, { code: 'OH', title: 'y'.repeat(64) })
  assert.ok(longest.length <= 256, 'the comma reads at most 256 bytes')
})

test('region lists keep two-letter codes with short names, sorted by name', () => {
  const list = parseRegionList({
    DE: { full_name: 'Germany', bounding_box: {} }, AT: { full_name: 'Austria' }, usa: { full_name: 'Wrong code' },
    FR: { full_name: '' }, GB: { full_name: 'Line\nbreak' }, ES: { full_name: 'x'.repeat(65) },
  })
  assert.deepEqual(list, [{ code: 'AT', title: 'Austria' }, { code: 'DE', title: 'Germany' }])
  for (const value of [null, [], {}, { usa: { full_name: 'Wrong' } }]) assert.throws(() => parseRegionList(value), /could not be read/)
})

test('the screen follows the comma: deleting, downloading, failed, queued, then the saved region', () => {
  assert.equal(mapsPhase(status), 'ready')
  assert.equal(mapsPhase({ ...status, downloadedAt: null }), 'missing')
  assert.equal(mapsPhase({ ...status, outdated: true }), 'outdated')
  assert.equal(mapsPhase({ ...status, pending: true }), 'queued')
  assert.equal(mapsPhase({ ...status, pending: true, failed: true }), 'failed')
  assert.equal(mapsPhase({ ...status, downloading: true, pending: true }), 'downloading')
  assert.equal(mapsPhase({ ...status, deleting: true, downloading: true }), 'deleting')
  assert.equal(mapsPhase({ ...status, country: null, state: null }), 'none')
  assert.equal(canChangeMaps(status), true)
  for (const change of [{ parked: false }, { downloading: true }, { deleting: true }]) assert.equal(canChangeMaps({ ...status, ...change }), false)
  assert.equal(regionLabel(status), 'Ohio, United States')
  assert.equal(regionLabel({ ...status, state: { code: 'All', title: 'All states' } }), 'United States, all states')
  assert.equal(regionLabel({ country: { code: 'DE', title: 'Germany' }, state: null }), 'Germany')
})

test('the comma answers a map change with 0 or the reason it refused', () => {
  assert.doesNotThrow(() => mapsReply(Uint8Array.of(0)))
  assert.throws(() => mapsReply(Uint8Array.of(2)), /downloading/)
  assert.throws(() => mapsReply(Uint8Array.of(3)), /deleting/)
  assert.throws(() => mapsReply(Uint8Array.of(9)), /Unexpected/)
  assert.throws(() => mapsReply(new Uint8Array()), /Unexpected/)
})

test('map control is announced in the second capability byte', () => {
  assert.equal(supportsMaps(Uint8Array.of(5, 255)), false)
  assert.equal(supportsMaps(Uint8Array.of(5, 255, 1)), true)
})
