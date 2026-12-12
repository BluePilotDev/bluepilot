import assert from 'node:assert/strict'
import test from 'node:test'
import { commaOrigin } from './companionApi.ts'

test('a transfer address must be on the comma local network', () => {
  assert.equal(commaOrigin('http://10.12.3.4:41234'), 'http://10.12.3.4:41234')
  assert.equal(commaOrigin('comma.local:8090'), 'http://comma.local:8090')
  assert.throws(() => commaOrigin('http://example.com'))
  assert.throws(() => commaOrigin('http://user@comma.local'))
})
