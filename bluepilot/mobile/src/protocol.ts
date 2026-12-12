import { gcm } from '@noble/ciphers/aes.js'
import { hmac } from '@noble/hashes/hmac.js'
import { sha256 } from '@noble/hashes/sha2.js'
import { concatBytes, utf8ToBytes } from '@noble/hashes/utils.js'

export const CHARACTERISTIC = '5545f277-e7ea-4370-ac1d-8e4b9bd3a650'
const REQUEST_PREFIX = utf8ToBytes('BluePilot Companion v1 request\0')
const REPLY_KEY_LABEL = utf8ToBytes('BluePilot Companion v1 reply key')
const READ_AAD = utf8ToBytes('BluePilot Companion v1 BPHideOnroadBorder')
const SESSION_REQUEST = utf8ToBytes('BluePilot Companion v2 session\0')
const RECONNECT_REQUEST = utf8ToBytes('BluePilot Companion v2 reconnect\0')
const COMMAND_KEY = utf8ToBytes('BluePilot Companion v2 command\0')
const RESPONSE_KEY = utf8ToBytes('BluePilot Companion v2 response\0')
const RESPONSE_AAD = utf8ToBytes('BluePilot Companion v2')
const ROUTE_QUERY_KEY = utf8ToBytes('BluePilot Companion v2 route query\0')
const ROUTE_QUERY_AAD = utf8ToBytes('BluePilot Companion v2 route query')
export const MAX_ROUTE_QUERY = 2048
const LIVE_DOMAIN = 'BluePilot Companion live v1'
const DOWNLOAD_AAD = utf8ToBytes('BluePilot Companion v1 clip')
const LOG_AAD = utf8ToBytes('BluePilot Companion v1 route log\0')
export const MAX_CLIP_BYTES = 16 * 1024 * 1024
const PAIRING_QR = /^bluepilot-companion:v1:([0-9a-f]{8}-[0-9a-f]{4}-4[0-9a-f]{3}-[89ab][0-9a-f]{3}-[0-9a-f]{12}):([A-Za-z0-9_-]{43})$/

export function supportsParkedHotspotPolling(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 1) !== 0
}

export function supportsStorageReport(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 2) !== 0
}

export function supportsRouteRefresh(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 4) !== 0
}

export function supportsTerminal(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 8) !== 0
}

export function supportsTerminalPty(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 16) !== 0
}

export function supportsDiagnostics(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 32) !== 0
}

export function supportsSubmodules(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 64) !== 0
}

export function supportsPhoneName(hello: Uint8Array) {
  return ((hello[1] ?? 0) & 128) !== 0
}

/** The first capability byte is full: a comma with map control sends a second one. */
export function supportsMaps(hello: Uint8Array) {
  return ((hello[2] ?? 0) & 1) !== 0
}

/** Software repairs (restart updater, file ownership, discard, rebuild, reset to origin): the second byte's second bit. */
export function supportsRepairs(hello: Uint8Array) {
  return ((hello[2] ?? 0) & 2) !== 0
}

export function parsePairingCode(text: string) {
  const match = PAIRING_QR.exec(text)
  if (!match) throw new Error('Scan a BluePilot pairing code from the comma.')
  const [, service, encoded] = match
  const secret = Uint8Array.from(atob(encoded.replace(/-/g, '+').replace(/_/g, '/') + '='), c => c.charCodeAt(0))
  return { service, secret }
}

export function makeRequest(secret: Uint8Array, nonce: Uint8Array) {
  if (nonce.length !== 8 || secret.length !== 32) throw new Error('Invalid pairing request')
  return concatBytes(nonce, hmac(sha256, secret, concatBytes(REQUEST_PREFIX, nonce)).slice(0, 12))
}

export function decodeSetting(secret: Uint8Array, nonce: Uint8Array, reply: Uint8Array) {
  if (reply.length !== 17 || nonce.length !== 8 || secret.length !== 32) {
    throw new Error('Invalid response from the comma')
  }
  const key = hmac(sha256, secret, REPLY_KEY_LABEL)
  const value = gcm(key, concatBytes(new Uint8Array(4), nonce), READ_AAD).decrypt(reply)[0]
  if (value !== 0 && value !== 1) throw new Error('Invalid setting value')
  return value === 1
}

export function startSession(secret: Uint8Array, nonce: Uint8Array, challenge?: Uint8Array, live = false) {
  if (secret.length !== 32 || nonce.length !== 8 ||
      (live ? challenge?.length !== 17 || challenge[0] !== 1 : challenge && challenge.length !== 16)) {
    throw new Error('Invalid pairing request')
  }
  const transcript = challenge ? concatBytes(challenge, nonce) : nonce
  const prefix = live ? utf8ToBytes(LIVE_DOMAIN + ' reconnect\0') : challenge ? RECONNECT_REQUEST : SESSION_REQUEST
  const proof = concatBytes(nonce, hmac(sha256, secret, concatBytes(prefix, transcript)).slice(0, 12))
  const commandKey = hmac(sha256, secret, concatBytes(live ? utf8ToBytes(LIVE_DOMAIN + ' command\0') : COMMAND_KEY, transcript))
  const responseKey = hmac(sha256, secret, concatBytes(live ? utf8ToBytes(LIVE_DOMAIN + ' response\0') : RESPONSE_KEY, transcript))
  const aad = live ? utf8ToBytes(LIVE_DOMAIN) : RESPONSE_AAD

  function command(sequence: number, operation: number, argument: number, fragment?: Uint8Array) {
    if (!Number.isInteger(sequence) || sequence <= 0 || sequence > 0xffffffff ||
        !Number.isInteger(argument) || argument < 0 || argument > 0xffffff) {
      throw new Error('Invalid Bluetooth command')
    }
    const body = new Uint8Array(8)
    const view = new DataView(body.buffer)
    view.setUint32(0, sequence)
    view.setUint32(4, (operation << 24) | argument)
    const data = fragment?.length ? concatBytes(body, fragment) : body
    return concatBytes(data, hmac(sha256, commandKey, data).slice(0, 12))
  }

  function decode(sequence: number, reply: Uint8Array) {
    const responseNonce = new Uint8Array(12)
    new DataView(responseNonce.buffer).setUint32(8, sequence)
    return gcm(responseKey, responseNonce, aad).decrypt(reply)
  }

  function routeQuery(sequence: number, text: Uint8Array) {
    if (live || text.length > MAX_ROUTE_QUERY - 16) throw new Error('Route search is too large for Bluetooth.')
    const nonce = new Uint8Array(12)
    new DataView(nonce.buffer).setUint32(8, sequence)
    const key = hmac(sha256, secret, concatBytes(ROUTE_QUERY_KEY, transcript))
    return gcm(key, nonce, ROUTE_QUERY_AAD).encrypt(text)
  }

  return { proof, command, decode, routeQuery }
}

export async function readDocument(read: (offset: number) => Promise<Uint8Array>, signal?: AbortSignal): Promise<unknown> {
  function checkAbort() {
    if (signal?.aborted) throw new DOMException('Bluetooth transfer cancelled', 'AbortError')
  }
  checkAbort()
  const first = await read(0)
  if (first.length < 3) throw new Error('The comma returned incomplete data.')
  const total = new DataView(first.buffer, first.byteOffset, first.byteLength).getUint16(0)
  const body = new Uint8Array(total)
  let offset = first.length - 2
  if (offset > total) throw new Error('The comma returned an invalid data length.')
  body.set(first.subarray(2))
  while (offset < total) {
    checkAbort()
    const page = await read(offset)
    if (!page.length || offset + page.length > total) throw new Error('The comma returned an invalid data page.')
    body.set(page, offset)
    offset += page.length
  }
  checkAbort()
  return JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(body))
}

function decryptDownload(keyHex: string, sealed: Uint8Array, aad: Uint8Array) {
  if (!/^[0-9a-f]{64}$/.test(keyHex) || sealed.length <= 28 || sealed.length > MAX_CLIP_BYTES + 28) {
    throw new Error('Invalid encrypted download')
  }
  const key = Uint8Array.from(keyHex.match(/../g) ?? [], hex => Number.parseInt(hex, 16))
  return gcm(key, sealed.subarray(0, 12), aad).decrypt(sealed.subarray(12))
}

export function decodeClip(keyHex: string, sealed: Uint8Array) {
  const bytes = decryptDownload(keyHex, sealed, DOWNLOAD_AAD)
  if (new TextDecoder().decode(bytes.subarray(4, 8)) !== 'ftyp') throw new Error('Download is not an MP4')
  return bytes
}

export function decodeRouteLog(keyHex: string, sealed: Uint8Array, filename: string, size: number) {
  if (!/^(qlog|rlog)(\.(zst|bz2))?$/.test(filename) || sealed.length !== size + 28) {
    throw new Error('Invalid recording log download')
  }
  return decryptDownload(keyHex, sealed, concatBytes(LOG_AAD, utf8ToBytes(filename)))
}
