import { Capacitor, CapacitorHttp, registerPlugin } from '@capacitor/core'
import type { PluginListenerHandle } from '@capacitor/core'
import { concatBytes } from '@noble/hashes/utils.js'
import type { SessionTransport } from './bluetooth'
import { matchAnnouncement, sessionAddress } from './wifiAnnouncement'

/**
 * The paired comma on the same Wi-Fi network. While parked it announces `_bpcompanion._tcp` with a random nonce and a
 * tag made from the pairing secret, so only this phone recognizes it, and runs the same sealed session as Bluetooth.
 */
const Discovery = registerPlugin<{
  start(): Promise<void>
  stop(): Promise<void>
  phoneName(): Promise<{ name?: string }>
  addListener(eventName: 'found', listener: (event: { txt: Record<string, string> }) => void): Promise<PluginListenerHandle>
}>('CompanionDiscovery')

// The browsers report a service when it appears, not while it stays. Starting a new search makes them report the
// announcements still on the network, so the comma keeps counting as heard for as long as it is there.
const REBROWSE_MS = 45_000

/** Reports the paired comma's address each time it is heard on this network, until the returned stop is called. */
export function watchWifiComma(secret: Uint8Array, found: (address: string) => void) {
  if (!Capacitor.isNativePlatform()) return () => {}
  let stopped = false
  let handle: PluginListenerHandle | undefined
  let timer: ReturnType<typeof setInterval> | undefined
  void Discovery.addListener('found', ({ txt }) => {
    const address = matchAnnouncement(secret, txt ?? {})
    if (address && !stopped) found(address)
  }).then(value => {
    handle = value
    if (stopped) {
      void value.remove()
      return
    }
    void Discovery.start().catch(() => {})
    timer = setInterval(() => {
      if (!stopped && document.visibilityState === 'visible') void Discovery.start().catch(() => {})
    }, REBROWSE_MS)
  }).catch(() => {})
  // Back in front: search at once, so a comma on this network is used before a Bluetooth reconnect gets far.
  const foreground = () => {
    if (!stopped && handle && document.visibilityState === 'visible') void Discovery.start().catch(() => {})
  }
  document.addEventListener('visibilitychange', foreground)
  return () => {
    stopped = true
    clearInterval(timer)
    document.removeEventListener('visibilitychange', foreground)
    void handle?.remove()
    void Discovery.stop().catch(() => {})
  }
}

const ADDRESS_KEY = 'bp.companion.wifiAddress'

/**
 * The address of the last Wi-Fi session to this comma. The app tries it alongside Bluetooth before the comma is heard
 * again: the address is only a hint, since a session still has to answer the pairing challenge.
 */
export function lastWifiAddress(identity: string) {
  try {
    const saved = JSON.parse(localStorage.getItem(ADDRESS_KEY) ?? 'null') as { identity?: unknown; address?: unknown } | null
    return saved?.identity === identity && typeof saved.address === 'string' && sessionAddress(saved.address) ? saved.address : null
  } catch {
    return null
  }
}

export function saveWifiAddress(identity: string, address: string | null) {
  try {
    if (address) localStorage.setItem(ADDRESS_KEY, JSON.stringify({ identity, address }))
    else localStorage.removeItem(ADDRESS_KEY)
  } catch { /* only the next start's head start is lost */ }
}

const PHONE_NAME_KEY = 'bp.companion.phoneName'

/** The name the person typed for this phone in the app, if any. */
export function customPhoneName() {
  try { return localStorage.getItem(PHONE_NAME_KEY)?.trim() ?? '' } catch { return '' }
}

export function saveCustomPhoneName(name: string) {
  try {
    if (name.trim()) localStorage.setItem(PHONE_NAME_KEY, name.trim().slice(0, 40))
    else localStorage.removeItem(PHONE_NAME_KEY)
  } catch { /* the name is still sent for this session */ }
}

/** The phone's own name: what the person set on iOS only once Apple grants the device-name entitlement, else "iPhone". */
export async function systemPhoneName() {
  if (!Capacitor.isNativePlatform()) return ''
  try { return (await Discovery.phoneName()).name?.trim() ?? '' } catch { return '' }
}

export async function phoneName() {
  return customPhoneName() || await systemPhoneName()
}

const toBase64 = (bytes: Uint8Array) => btoa(String.fromCharCode(...bytes))
const fromBase64 = (text: string) => Uint8Array.from(atob(text.trim()), char => char.charCodeAt(0))

export class WifiSessionLost extends Error {}

/** The session's byte channel over HTTP: the first read is the comma's challenge, each write's reply is the next read. */
export function wifiTransport(address: string): SessionTransport {
  const origin = `http://${address}/api/companion/session`
  let lost: (() => void) | undefined
  let handle: Uint8Array | null = null
  let token: Uint8Array | null = null
  let pending: Uint8Array | null = null
  let closed = false

  async function call(path: string, body?: Uint8Array, timeout = 8_000) {
    if (closed) throw new WifiSessionLost('The Wi-Fi session to the comma closed.')
    const request = { url: `${origin}/${path}`, connectTimeout: 3_000, readTimeout: timeout, disableRedirects: true, responseType: 'text' as const }
    const response = await (body ? CapacitorHttp.post({ ...request, data: toBase64(body), headers: { 'Content-Type': 'text/plain' } }) :
      CapacitorHttp.get(request)).catch(() => null)
    if (response?.status !== 200 || typeof response.data !== 'string') {
      // A refused command means the comma ended the session (driving, idle, forgotten); a dropped one means the network.
      closed = true
      lost?.()
      throw new WifiSessionLost('The Wi-Fi link to the comma dropped.')
    }
    return fromBase64(response.data)
  }

  return {
    kind: 'wifi',
    connect: async onLost => { lost = onLost },
    read: async timeout => {
      if (pending) {
        const reply = pending
        pending = null
        return reply
      }
      if (token || handle) throw new Error('Nothing to read from the comma.')
      const reply = await call('challenge', undefined, timeout)
      if (reply.length !== 32) throw new Error('Invalid challenge from the comma.')
      handle = reply.slice(0, 16)
      return reply.slice(16)
    },
    write: async (value, timeout) => {
      if (!token) {
        if (!handle) throw new Error('Read the comma’s challenge first.')
        const reply = await call('open', concatBytes(handle, value), timeout)
        if (reply.length <= 16) throw new Error('Invalid session reply from the comma.')
        token = reply.slice(0, 16)
        pending = reply.slice(16)
        return
      }
      pending = await call('command', concatBytes(token, value), timeout)
    },
    disconnect: async () => { closed = true },
    mtu: async () => 512,
  }
}
