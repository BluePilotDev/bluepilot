import assert from 'node:assert/strict'
import test from 'node:test'
import { fordImageUrl, imageDataUrl, recordCurrent, validVin } from './vehicleImage.ts'

// The demo truck's made-up VIN (demoDiagnostics.ts); no real VIN belongs in the repository.
const vin = '1FTFW1E80PFA00000'

test('asks build.ford.com for the three-quarter front render', () => {
  assert.equal(fordImageUrl(vin),
    `https://build.ford.com/dig/direct/HD-TILE/Vin[${vin}]/EXT/4/vehicle.png?fp_width=1080&fp_height=608&imformat=chrome`)
  assert.match(fordImageUrl(vin, 1), /\/EXT\/1\/vehicle\.png/)
  assert.throws(() => fordImageUrl(vin, 6))
})

test('sends only a well-formed VIN', () => {
  assert.equal(validVin(vin), true)
  assert.equal(validVin(vin.toLowerCase()), false)
  assert.equal(validVin('1FTFW1E80PFA0000'), false)
  assert.equal(validVin('1FTFW1E80PFAO0000'), false) // O is not a VIN character
  assert.equal(validVin('1FTFW1E80PFA0000]/x'), false)
  assert.equal(validVin(null), false)
  assert.throws(() => fordImageUrl('1FTFW1E80PFA0000]'))
})

test('keeps a PNG or JPEG and refuses Ford’s SVG placeholder', () => {
  const png = Buffer.from([0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a, 0, 0, 0, 13]).toString('base64')
  assert.equal(imageDataUrl(png), `data:image/png;base64,${png}`)
  const jpeg = Buffer.from([0xff, 0xd8, 0xff, 0xe0, 0, 16]).toString('base64')
  assert.equal(imageDataUrl(jpeg), `data:image/jpeg;base64,${jpeg}`)
  assert.equal(imageDataUrl(Buffer.from('<svg xmlns="http://www.w3.org/2000/svg"/>').toString('base64')), null)
  assert.equal(imageDataUrl(Buffer.from('<html>Access Denied</html>').toString('base64')), null)
  assert.equal(imageDataUrl(''), null)
  assert.equal(imageDataUrl('not base64!'), null)
})

test('a saved image answers for its VIN; a miss is asked again after a day', () => {
  const now = 1_000_000_000
  assert.equal(recordCurrent({ vin, image: 'data:image/png;base64,AA', checkedAt: 0 }, vin, now), true)
  assert.equal(recordCurrent({ vin, image: null, checkedAt: now - 3_600_000 }, vin, now), true)
  assert.equal(recordCurrent({ vin, image: null, checkedAt: now - 25 * 3_600_000 }, vin, now), false)
  assert.equal(recordCurrent({ vin: '1FTFW1E80PFA00001', image: 'data:image/png;base64,AA', checkedAt: now }, vin, now), false)
  assert.equal(recordCurrent(null, vin, now), false)
})
