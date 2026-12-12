import { Capacitor } from '@capacitor/core'
import type { PluginListenerHandle } from '@capacitor/core'
import { Hotspot, bindAndroidMedia, isAndroidHotspot, releaseAndroidMedia } from './hotspotBridge.ts'
import { verifyMediaEndpoint } from './mediaConnection.ts'
import type { CameraGrant } from './cameraSignaling'

const LEGACY_ORIGIN = 'http://172.29.165.1:8089'
export const HOTSPOT_DISCONNECTED = 'companionHotspotDisconnected'

export const supportsHotspot = () => Capacitor.isNativePlatform() && Capacitor.isPluginAvailable('CompanionHotspot')

export class HotspotJoinError extends Error {}

type HotspotNetwork = { address: string; ssid: string; expiresAt: number; camera: CameraGrant | null }
export type HotspotLease = Omit<HotspotNetwork, 'ssid'> & { readonly active: boolean; release: () => Promise<void> }

export async function waitForWifiReply(request: () => Promise<unknown>, signal: AbortSignal, waiting: 'pending' | 'wifi_restoring') {
  const deadline = performance.now() + (waiting === 'pending' ? 24_000 : 8_000)
  do {
    signal.throwIfAborted()
    const reply = await request()
    signal.throwIfAborted()
    if (!reply || typeof reply !== 'object') return reply
    const pending = waiting === 'pending' ? 'pending' in reply && reply.pending === true : 'code' in reply && reply.code === waiting
    if (!pending) return reply
    await new Promise<void>((resolve, reject) => {
      const timer = setTimeout(() => {
        signal.removeEventListener('abort', cancel)
        resolve()
      }, 350)
      const cancel = () => {
        clearTimeout(timer)
        reject(signal.reason)
      }
      signal.addEventListener('abort', cancel, { once: true })
    })
  } while (performance.now() < deadline)
  throw new Error('The comma did not finish switching Wi-Fi.')
}

function waitForJoin<T>(work: Promise<T>, signal?: AbortSignal) {
  if (!signal) return work
  return new Promise<T>((resolve, reject) => {
    const abort = () => reject(signal.reason)
    signal.addEventListener('abort', abort, { once: true })
    void work.then(resolve, reject).finally(() => signal.removeEventListener('abort', abort))
    if (signal.aborted) abort()
  })
}

function credentials(value: unknown) {
  if (value && typeof value === 'object') {
    if ('error' in value && typeof value.error === 'string') throw new Error(value.error)
    if ('ssid' in value && typeof value.ssid === 'string' && /^BluePilot-[0-9a-f]{8}$/.test(value.ssid) &&
        'password' in value && typeof value.password === 'string' && /^[0-9a-f]{24}$/.test(value.password) &&
        'key' in value && typeof value.key === 'string' && /^[0-9a-f]{64}$/.test(value.key) &&
        'expiresIn' in value && Number.isInteger(value.expiresIn) &&
        typeof value.expiresIn === 'number' && value.expiresIn > 0 && value.expiresIn <= 600) {
      const address = 'address' in value ? value.address : LEGACY_ORIGIN
      const match = typeof address === 'string' ? /^http:\/\/172\.29\.165\.1:([1-9][0-9]{0,4})$/.exec(address) : null
      if (match && Number(match[1]) <= 65_535 && typeof address === 'string') {
        const camera = 'cameraKey' in value && typeof value.cameraKey === 'string' &&
          /^[0-9a-f]{64}$/.test(value.cameraKey) ? { address, key: value.cameraKey } : null
        return { address, ssid: value.ssid, password: value.password, key: value.key, expiresIn: value.expiresIn, camera }
      }
    }
  }
  throw new Error('The comma returned invalid hotspot credentials.')
}

export function createHotspot(start: (signal: AbortSignal) => Promise<unknown>, stop: () => Promise<void>) {
  let joined: HotspotNetwork | null = null
  let connecting: HotspotNetwork | null = null
  let pending: Promise<HotspotNetwork> | null = null
  let stopping: Promise<void> | null = null
  let closing: Promise<void> | null = null
  let joining: AbortController | null = null
  let lostListener: PluginListenerHandle | null = null
  let requested = false
  const holders = new Set<symbol>()

  async function detach() {
    joining?.abort()
    const current = joined ?? connecting
    const listener = lostListener
    joined = null
    connecting = null
    lostListener = null
    if (current) releaseAndroidMedia(current.address)
    if (listener) await listener.remove().catch(() => {})
    if (current) await Hotspot.leave({ ssid: current.ssid }).catch(() => {})
  }

  const stopOnce = () => stopping ??= stop()

  function close(forceRemoteStop = true) {
    if (closing) return closing
    holders.clear()
    const inFlight = pending
    const hadLease = joined !== null || connecting !== null
    closing = (async () => {
      const detached = detach()
      const stopRequest = (requested || forceRemoteStop) ? (inFlight ? stopOnce() : detached.then(stopOnce)) : undefined
      const [, stopped] = await Promise.allSettled([detached, stopRequest, inFlight])
      if (stopped.status === 'rejected') throw stopped.reason
    })().finally(() => {
      closing = null
      stopping = null
      requested = false
    })
    if (hadLease) globalThis.dispatchEvent(new Event(HOTSPOT_DISCONNECTED))
    return closing
  }

  function startJoin() {
    const controller = joining = new AbortController()
    pending = (async () => {
      let attemptedSSID: string | undefined
      try {
        if (isAndroidHotspot()) await Hotspot.prepare().catch(cause => {
          throw new HotspotJoinError(cause instanceof Error ? cause.message : 'Allow nearby Wi-Fi access to join the hotspot.', { cause })
        })
        controller.signal.throwIfAborted()
        requested = true
        const grant = credentials(await start(controller.signal))
        attemptedSSID = grant.ssid
        const expiresAt = Date.now() + grant.expiresIn * 1000
        connecting = { address: grant.address, ssid: grant.ssid, expiresAt, camera: grant.camera }
        controller.signal.throwIfAborted()
        if (isAndroidHotspot()) {
          lostListener = await Hotspot.addListener('hotspotLost', event => {
            if ((joined ?? connecting)?.ssid !== event.ssid) return
            void close().catch(() => {})
          })
          controller.signal.throwIfAborted()
        }
        await Hotspot.join({ ssid: grant.ssid, password: grant.password, address: grant.address }).catch(cause => {
          throw new HotspotJoinError(cause instanceof Error ? cause.message : 'The phone could not join the comma hotspot.', { cause })
        })
        controller.signal.throwIfAborted()
        if (isAndroidHotspot()) bindAndroidMedia(grant.address)
        await verifyMediaEndpoint(grant.address, grant.key, 12_000, controller.signal)
        controller.signal.throwIfAborted()
        joined = connecting
        connecting = null
        return joined
      } catch (error) {
        const attached = (joined ?? connecting)?.ssid === attemptedSSID
        await detach()
        // A system join can resolve after an earlier leave during cancellation.
        if (!attached && attemptedSSID) await Hotspot.leave({ ssid: attemptedSSID }).catch(() => {})
        if (requested) await stopOnce().catch(() => {})
        throw error
      }
    })().finally(() => {
      pending = null
      joining = null
    })
    return pending
  }

  function release(holder: symbol) {
    if (!holders.delete(holder) || holders.size > 0) return Promise.resolve()
    return close(false)
  }

  async function join(signal?: AbortSignal): Promise<HotspotLease> {
    signal?.throwIfAborted()
    if (!supportsHotspot()) throw new Error('Use shared Wi-Fi on this phone.')
    if (closing || (joined && Date.now() >= joined.expiresAt)) {
      await waitForJoin(closing ?? close(false), signal)
      return join(signal)
    }
    const holder = Symbol()
    holders.add(holder)
    try {
      const { address, expiresAt, camera } = await waitForJoin(joined ? Promise.resolve(joined) : pending ?? startJoin(), signal)
      signal?.throwIfAborted()
      if (!holders.has(holder)) throw new DOMException('The hotspot session ended.', 'AbortError')
      return {
        address, expiresAt, camera,
        get active() { return holders.has(holder) && joined !== null && Date.now() < expiresAt },
        release: () => release(holder),
      }
    } catch (error) {
      void release(holder).catch(() => {})
      throw error
    }
  }

  async function joinCamera(signal: AbortSignal) {
    signal.throwIfAborted()
    const { camera } = await join(signal)
    signal.throwIfAborted()
    if (!camera) throw new Error('The comma did not authorize video on the hotspot.')
    if (isAndroidHotspot()) await Hotspot.bindCamera({ address: camera.address })
    signal.throwIfAborted()
    return camera
  }

  return {
    get address() { return joined?.address ?? null },
    get active() { return joined !== null && Date.now() < joined.expiresAt },
    get connecting() { return pending !== null },
    close,
    lost() {
      holders.clear()
      void detach()
      globalThis.dispatchEvent(new Event(HOTSPOT_DISCONNECTED))
    },
    join,
    async joinExisting(signal?: AbortSignal) {
      if (closing) await waitForJoin(closing.catch(() => {}), signal)
      signal?.throwIfAborted()
      return pending || (joined && Date.now() < joined.expiresAt) ? join(signal) : null
    },
    joinCamera,
  }
}
