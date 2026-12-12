import assert from 'node:assert/strict'
import { createHmac } from 'node:crypto'
import { test } from 'node:test'

const key = 'ab'.repeat(32)
const origin = 'http://172.29.165.1:49152'
let incorrectProof = false

Object.assign(globalThis, {
  CapacitorCustomPlatform: { name: 'ios' },
  Capacitor: {
    PluginHeaders: [{ name: 'CapacitorHttp', methods: [{ name: 'get', rtype: 'promise' }] }],
    nativePromise: async (plugin: string, method: string, input: { url: string; disableRedirects: boolean; params: { nonce: string } }) => {
      assert.equal(plugin, 'CapacitorHttp')
      assert.equal(method, 'get')
      assert.equal(input.url, origin + '/api/companion/proof')
      assert.equal(input.disableRedirects, true)
      assert.match(input.params.nonce, /^[0-9a-f]{32}$/)
      const proof = createHmac('sha256', Buffer.from(key, 'hex')).update(Buffer.from(input.params.nonce, 'hex')).digest('hex')
      return { status: 200, data: { proof: incorrectProof ? '00'.repeat(32) : proof } }
    },
  },
})

const { ClipNetworkError, verifyMediaEndpoint } = await import('./mediaConnection.ts')

test('verifies Companion at the leased port and rejects a mismatched endpoint', async () => {
  await verifyMediaEndpoint(origin, key, 100)
  incorrectProof = true
  await assert.rejects(verifyMediaEndpoint(origin, key, 100), error => error instanceof Error &&
    !(error instanceof ClipNetworkError) && /did not match/.test(error.message))
})
