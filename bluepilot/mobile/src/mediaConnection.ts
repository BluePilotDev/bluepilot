import { CapacitorHttp } from '@capacitor/core'
import { hmac } from '@noble/hashes/hmac.js'
import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, hexToBytes } from '@noble/hashes/utils.js'
import { androidMediaFor } from './hotspotBridge.ts'

export class ClipNetworkError extends Error {}

export async function verifyMediaEndpoint(origin: string, key: string, waitMs: number, signal?: AbortSignal) {
  if (!/^[0-9a-f]{64}$/.test(key)) throw new Error('The comma returned an invalid Wi-Fi key.')
  const secret = hexToBytes(key)
  const deadline = Date.now() + waitMs
  const androidMedia = androidMediaFor(origin)
  while (!signal?.aborted && Date.now() < deadline) {
    const nonce = crypto.getRandomValues(new Uint8Array(16))
    const expected = bytesToHex(hmac(sha256, secret, nonce))
    const timeout = Math.min(2_000, deadline - Date.now())
    if (timeout <= 0) break
    const hexNonce = bytesToHex(nonce)
    const response = await (androidMedia ? androidMedia.getProof({ address: origin, nonce: hexNonce, timeout }) :
      CapacitorHttp.get({
        url: origin + '/api/companion/proof',
        params: { nonce: hexNonce },
        connectTimeout: timeout,
        readTimeout: timeout,
        disableRedirects: true,
      })).catch(() => null)
    if (response?.status === 200) {
      if (response.data?.proof === expected) return
      throw new Error('The Wi-Fi endpoint did not match your paired comma.')
    }
    await new Promise(resolve => setTimeout(resolve, 400))
  }
  throw new ClipNetworkError('The comma did not respond over Wi-Fi. Check that Companion can access the local network.')
}
