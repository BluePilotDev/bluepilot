import assert from 'node:assert/strict'
import { test } from 'node:test'
import { CameraNetworkError, parseCameraGrant } from './cameraSignaling.ts'
import { waitForWifiReply } from './hotspot.ts'

test('camera grants only accept a local Wi-Fi endpoint from the Bluetooth reply', () => {
  const key = 'ab'.repeat(32)
  for (const address of ['http://10.3.1.2:8089', 'http://172.29.165.1:65535', 'http://192.168.0.2:61787']) {
    assert.deepEqual(parseCameraGrant({ address, key }), { address, key })
  }
  for (const address of ['https://192.168.1.2:8089', 'http://192.168.1.2:99999', 'http://192.168.1.2:8089/path',
    'http://172.32.0.1:8089', 'http://10.1.256.2:8089', 'http://localhost:8000']) {
    assert.throws(() => parseCameraGrant({ address, key }), /valid local camera grant/)
  }
  assert.throws(() => parseCameraGrant({ error: 'Connect to local Wi-Fi' }), /Connect to local Wi-Fi/)
  assert.throws(() => parseCameraGrant({ code: 'wifi_unavailable', error: 'No shared Wi-Fi' }), CameraNetworkError)
  assert.throws(() => parseCameraGrant({ address: 'http://192.168.0.2:8089', key: 'short' }))
})

test('hotspot polling honors cancellation and rechecks a Wi-Fi restoration without restarting the attempt', async () => {
  const cancel = new AbortController()
  let writes = 0
  await assert.rejects(waitForWifiReply(async () => {
    writes++
    cancel.abort()
    return { pending: true }
  }, cancel.signal, 'pending'), { name: 'AbortError' })
  assert.equal(writes, 1)
  const ready = { address: 'http://192.168.0.2:8089' }
  const replies = [{ code: 'wifi_restoring' }, ready]
  assert.equal(await waitForWifiReply(async () => replies.shift(), new AbortController().signal, 'wifi_restoring'), ready)
})
