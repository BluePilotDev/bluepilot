import assert from 'node:assert/strict'
import { test } from 'node:test'
import { matchAnnouncement, sessionAddress } from './wifiAnnouncement.ts'

const secret = Uint8Array.from({ length: 32 }, (_, index) => index)
// lan.announcement_tag(bytes(range(32)), bytes(range(8))) on the comma.
const announced = { v: '1', n: '0001020304050607', t: 'e8d91b547927cdb5', a: '192.168.1.20:41234' }

test('the paired comma is recognized from its announcement', () => {
  assert.equal(matchAnnouncement(secret, announced), '192.168.1.20:41234')
})

test('another comma, a changed nonce or a public address is ignored', () => {
  assert.equal(matchAnnouncement(new Uint8Array(32), announced), null)
  assert.equal(matchAnnouncement(secret, { ...announced, n: '0001020304050608' }), null)
  assert.equal(matchAnnouncement(secret, { ...announced, a: '8.8.8.8:41234' }), null)
  assert.equal(matchAnnouncement(secret, { ...announced, a: '192.168.1.20' }), null)
  assert.equal(matchAnnouncement(secret, { ...announced, v: '2' }), null)
})

test('a saved session address is only a private host and a valid port', () => {
  assert.equal(sessionAddress('192.168.1.20:41234'), true)
  assert.equal(sessionAddress('192.168.1.20:8080'), true)
  assert.equal(sessionAddress('8.8.8.8:41234'), false)
  assert.equal(sessionAddress('192.168.1.20'), false)
  assert.equal(sessionAddress('192.168.1.20:0'), false)
  assert.equal(sessionAddress('http://192.168.1.20:41234'), false)
})
