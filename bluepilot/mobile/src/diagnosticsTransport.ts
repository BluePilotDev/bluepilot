import { CapacitorHttp } from '@capacitor/core'
import { androidMediaFor } from './hotspotBridge.ts'
import { verifyMediaEndpoint } from './mediaConnection.ts'
import { DIAGNOSTICS, openWifiReply } from './diagnosticsProtocol.ts'
import type { ActionArmed, ActionResult, DeviceAction, DiagnosticsRead, LogLink, WifiGrant } from './diagnosticsProtocol'

/** The Bluetooth side of Diagnostics, from bluetooth.ts or the demo. */
export type DiagnosticsLink = {
  read: (kind: DiagnosticsRead, argument: number, signal?: AbortSignal) => Promise<unknown>
  arm: (action: DeviceAction, process?: number) => Promise<ActionArmed | ActionResult>
  confirm: (token: number) => Promise<ActionResult>
  wifiGrant: (signal?: AbortSignal) => Promise<WifiGrant | null>
  keepAlive: () => Promise<void>
}

/** Reads logs, health and params over the comma's media listener when it can, else over the session. */
export type DiagnosticsReader = {
  link: LogLink
  read: (kind: DiagnosticsRead, argument: number, signal?: AbortSignal) => Promise<unknown>
  close: () => void
}

export class WifiReadFailed extends Error {}

const KEEP_ALIVE_MS = 45_000

/** Reads over the Companion session itself, labelled by the transport that session runs on. */
export function sessionReader(link: DiagnosticsLink, transport: LogLink = 'ble'): DiagnosticsReader {
  return { link: transport, read: link.read, close: () => {} }
}

/**
 * Wi-Fi when the comma offers its media listener and the phone can reach it, otherwise Bluetooth. The Bluetooth
 * session stays open (and is pinged) underneath: it authorizes the Wi-Fi listener.
 */
export async function openDiagnosticsReader(link: DiagnosticsLink, signal?: AbortSignal, transport: LogLink = 'ble'): Promise<DiagnosticsReader> {
  let grant: WifiGrant | null = null
  try {
    grant = await link.wifiGrant(signal)
    // Android binds a comma hotspot to the media plugin only; diagnostics stay on Bluetooth there.
    if (grant && !androidMediaFor(grant.address)) {
      await verifyMediaEndpoint(grant.address, grant.proofKey, 2_500, signal)
    } else {
      grant = null
    }
  } catch {
    signal?.throwIfAborted()
    grant = null
  }
  if (!grant) return sessionReader(link, transport)
  const { address, token, key } = grant
  const timer = setInterval(() => { void link.keepAlive().catch(() => {}) }, KEEP_ALIVE_MS)
  return {
    link: 'wifi',
    read: async (kind, argument, readSignal) => {
      readSignal?.throwIfAborted()
      const response = await CapacitorHttp.get({
        url: `${address}/api/companion/logs`, params: { op: String(DIAGNOSTICS[kind]), arg: String(argument) },
        headers: { 'X-Companion-Token': token }, connectTimeout: 3_000, readTimeout: 8_000, disableRedirects: true, responseType: 'json',
      }).catch(() => null)
      readSignal?.throwIfAborted()
      if (response?.status !== 200) throw new WifiReadFailed('The Wi-Fi link to the comma dropped.')
      return openWifiReply(key, typeof response.data === 'string' ? JSON.parse(response.data) : response.data)
    },
    close: () => clearInterval(timer),
  }
}
