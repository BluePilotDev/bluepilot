import { CapacitorHttp } from '@capacitor/core'
import { hmac } from '@noble/hashes/hmac.js'
import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, concatBytes, hexToBytes, utf8ToBytes } from '@noble/hashes/utils.js'

const DOMAIN = 'BluePilot Companion camera v1 '

export class CameraNetworkError extends Error {}

function localAddress(value: unknown): value is string {
  if (typeof value !== 'string') return false
  const match = /^http:\/\/([1-9][0-9]{0,2}(?:\.(?:0|[1-9][0-9]{0,2})){3}):([1-9][0-9]{0,4})$/.exec(value)
  if (!match || Number(match[2]) > 65_535) return false
  const [first, second, ...last] = match[1].split('.').map(Number)
  return last.every(part => part <= 255) && second <= 255 &&
    (first === 10 || first === 172 && second >= 16 && second <= 31 || first === 192 && second === 168)
}

export function parseCameraGrant(value: unknown) {
  if (value !== null && typeof value === 'object') {
    if ('code' in value && value.code === 'wifi_unavailable') {
      throw new CameraNetworkError('The comma has no shared Wi-Fi connection.')
    }
    if ('error' in value && typeof value.error === 'string') throw new Error(value.error)
    if ('address' in value && 'key' in value && localAddress(value.address) &&
        typeof value.key === 'string' && /^[0-9a-f]{64}$/.test(value.key)) {
      return { address: value.address, key: value.key }
    }
  }
  throw new Error('The comma did not return a valid local camera grant.')
}

export type CameraGrant = ReturnType<typeof parseCameraGrant>

function proof(key: Uint8Array, label: 'offer' | 'answer', nonce: Uint8Array, sdp: string) {
  return bytesToHex(hmac(sha256, key, concatBytes(utf8ToBytes(DOMAIN + label + '\0'), nonce, utf8ToBytes(sdp))))
}

function gathered(peer: RTCPeerConnection, signal: AbortSignal) {
  signal.throwIfAborted()
  if (peer.iceGatheringState === 'complete') return Promise.resolve()
  return new Promise<void>((resolve, reject) => {
    const timeout = setTimeout(() => finish(new Error('Could not prepare the local camera connection.')), 4_000)
    function finish(error?: unknown) {
      clearTimeout(timeout)
      peer.removeEventListener('icegatheringstatechange', changed)
      signal.removeEventListener('abort', cancelled)
      if (error) reject(error)
      else resolve()
    }
    const changed = () => { if (peer.iceGatheringState === 'complete') finish() }
    const cancelled = () => finish(signal.reason)
    peer.addEventListener('icegatheringstatechange', changed)
    signal.addEventListener('abort', cancelled, { once: true })
    changed()
  })
}

export async function offerRoadCamera(peer: RTCPeerConnection, grant: CameraGrant, signal: AbortSignal) {
  signal.throwIfAborted()
  peer.addTransceiver('video', { direction: 'recvonly' })
  await peer.setLocalDescription(await peer.createOffer())
  await gathered(peer, signal)
  const sdp = peer.localDescription?.sdp
  if (!sdp || !/a=rtpmap:[0-9]+ H264\/90000/i.test(sdp)) throw new Error('This phone cannot negotiate H.264 camera video.')
  if (!/^a=candidate:[^\r\n]+ udp [^\r\n]+ typ host/im.test(sdp)) throw new CameraNetworkError('No local camera route was available.')
  const nonce = crypto.getRandomValues(new Uint8Array(16))
  const key = hexToBytes(grant.key)
  const reply = await CapacitorHttp.post({
    url: grant.address + '/api/companion/camera',
    headers: { 'Content-Type': 'application/json' },
    data: { sdp, nonce: bytesToHex(nonce), proof: proof(key, 'offer', nonce, sdp) },
    disableRedirects: true, connectTimeout: 3_000, readTimeout: 7_000,
  }).catch(() => null)
  signal.throwIfAborted()
  if (!reply) throw new CameraNetworkError('The comma camera did not respond over Wi-Fi.')
  const answer = reply.data
  if (reply.status !== 200 || typeof answer?.sdp !== 'string' || answer.sdp.length > 16_384 ||
      answer.proof !== proof(key, 'answer', nonce, answer.sdp)) {
    throw new Error('Could not authenticate the comma’s camera response.')
  }
  await peer.setRemoteDescription({ type: 'answer', sdp: answer.sdp })
  await new Promise<void>((resolve, reject) => {
    const timeout = setTimeout(() => finish(new CameraNetworkError('Could not reach the comma camera over Wi-Fi.')), 6_000)
    function finish(error?: unknown) {
      clearTimeout(timeout)
      peer.removeEventListener('connectionstatechange', changed)
      signal.removeEventListener('abort', cancelled)
      if (error) reject(error)
      else resolve()
    }
    function changed() {
      if (peer.connectionState === 'connected') finish()
      if (['failed', 'closed', 'disconnected'].includes(peer.connectionState)) {
        finish(new CameraNetworkError('Could not reach the comma camera over Wi-Fi.'))
      }
    }
    const cancelled = () => finish(signal.reason)
    peer.addEventListener('connectionstatechange', changed)
    signal.addEventListener('abort', cancelled, { once: true })
    if (signal.aborted) cancelled()
    else changed()
  })
}
