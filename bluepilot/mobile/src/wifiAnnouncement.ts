import { hmac } from '@noble/hashes/hmac.js'
import { sha256 } from '@noble/hashes/sha2.js'
import { bytesToHex, concatBytes, hexToBytes, utf8ToBytes } from '@noble/hashes/utils.js'

const ANNOUNCE_TAG = utf8ToBytes('BluePilot Companion v2 lan\0')
const ADDRESS = /^(\d{1,3}(?:\.\d{1,3}){3}):(\d{1,5})$/

function privateAddress(host: string) {
  const [a, b] = host.split('.').map(Number)
  return a === 10 || (a === 172 && b >= 16 && b <= 31) || (a === 192 && b === 168)
}

/** A `host:port` a comma could announce: a private IPv4 address and a valid port. */
export function sessionAddress(value: string) {
  const match = ADDRESS.exec(value)
  return Boolean(match && privateAddress(match[1]) && Number(match[2]) >= 1 && Number(match[2]) <= 65535)
}

/** The comma's `host:port` when the announcement is from the comma paired with `secret`, else null. */
export function matchAnnouncement(secret: Uint8Array, txt: Record<string, string>) {
  if (txt.v !== '1' || !/^[0-9a-f]{16}$/.test(txt.n ?? '') || !/^[0-9a-f]{16}$/.test(txt.t ?? '')) return null
  const match = ADDRESS.exec(txt.a ?? '')
  if (!match || !privateAddress(match[1]) || Number(match[2]) < 1 || Number(match[2]) > 65535) return null
  const expected = bytesToHex(hmac(sha256, secret, concatBytes(ANNOUNCE_TAG, hexToBytes(txt.n))).slice(0, 8))
  return expected === txt.t ? `${match[1]}:${match[2]}` : null
}
