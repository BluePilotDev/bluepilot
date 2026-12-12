import type { CompanionConnection } from './bluetooth'
import type { ClipRange, DriveClipRange } from './companionApi'
import type { ClipDownload } from './downloads'
import { HotspotJoinError, supportsHotspot } from './hotspot.ts'
import type { HotspotLease } from './hotspot.ts'
import { ClipNetworkError } from './mediaConnection.ts'
import { notePhoneEvent } from './companionSupport.ts'
import { holdSession } from './sessionHolds.ts'

export type ClipTransferStage = 'checking-wifi' | 'joining-hotspot'

export async function transferClip<T>(
  connection: CompanionConnection, number: number, range: ClipRange | DriveClipRange | undefined,
  receive: (grant: ClipDownload, connectTimeout: number) => Promise<T>,
  signal?: AbortSignal, keepHotspot?: (lease: HotspotLease) => void,
) {
  return transferAuthorizedClip(connection, () => connection.authorizeDownload(number, range), receive, signal, keepHotspot)
}

/**
 * The grant, the media listener and any hotspot belong to the session that authorized the clip, so the transfer holds
 * that session on its transport until it ends (sessionHolds.ts).
 */
export async function transferAuthorizedClip<T>(
  connection: CompanionConnection, authorize: () => Promise<ClipDownload>,
  receive: (grant: ClipDownload, connectTimeout: number) => Promise<T>,
  signal?: AbortSignal, keepHotspot?: (lease: HotspotLease) => void,
  onStage?: (stage: ClipTransferStage) => void,
) {
  const release = holdSession()
  try {
    return await transferOnSession(connection, authorize, receive, signal, keepHotspot, onStage)
  } finally {
    release()
  }
}

async function transferOnSession<T>(
  connection: CompanionConnection, authorize: () => Promise<ClipDownload>,
  receive: (grant: ClipDownload, connectTimeout: number) => Promise<T>,
  signal?: AbortSignal, keepHotspot?: (lease: HotspotLease) => void,
  onStage?: (stage: ClipTransferStage) => void,
) {
  const hotspot = connection.hotspot
  const canSwitch = supportsHotspot()
  const receiveOnNetwork = async (timeout: number, address?: string) => {
    signal?.throwIfAborted()
    const grant = await authorize().catch(error => {
      signal?.throwIfAborted()
      notePhoneEvent(connection.identity, 'media_authorization_failed')
      throw error
    })
    signal?.throwIfAborted()
    if (address !== undefined && grant.address !== address) {
      throw new ClipNetworkError('The temporary Wi-Fi session ended.')
    }
    return receive(grant, timeout)
  }

  async function trySharedNetwork() {
    onStage?.('checking-wifi')
    try {
      return await receiveOnNetwork(canSwitch ? 5_000 : 30_000)
    } catch (error) {
      signal?.throwIfAborted()
      notePhoneEvent(connection.identity, error instanceof ClipNetworkError ? 'media_wifi_unreachable' : 'media_receive_failed')
      throw error
    }
  }

  async function receiveOverHotspot(lease: HotspotLease) {
    let retained = false
    try {
      onStage?.('checking-wifi')
      const result = await receiveOnNetwork(30_000, lease.address)
      if (!signal?.aborted) {
        notePhoneEvent(connection.identity, 'hotspot_receive_ok')
        if (keepHotspot) {
          keepHotspot(lease)
          retained = true
        }
      }
      return result
    } catch (error) {
      signal?.throwIfAborted()
      notePhoneEvent(connection.identity, 'hotspot_receive_failed')
      throw error
    } finally {
      if (!retained) await lease.release().catch(() => {})
    }
  }

  let joinError: Error | undefined
  if (hotspot.connecting) onStage?.('joining-hotspot')
  const existing = await hotspot.joinExisting(signal).catch(error => {
    signal?.throwIfAborted()
    if (!(error instanceof HotspotJoinError || error instanceof ClipNetworkError)) throw error
    notePhoneEvent(connection.identity, 'hotspot_join_failed')
    joinError = error
    return null
  })
  if (existing) {
    try {
      return await receiveOverHotspot(existing)
    } catch (error) {
      if (!(error instanceof ClipNetworkError)) throw error
    }
  }
  if (hotspot.address) await hotspot.close().catch(() => {})
  try {
    return await trySharedNetwork()
  } catch (error) {
    if (!canSwitch || !(error instanceof ClipNetworkError)) throw error
    if (joinError) throw joinError
  }
  onStage?.('joining-hotspot')
  const lease = await hotspot.join(signal).catch(error => {
    signal?.throwIfAborted()
    notePhoneEvent(connection.identity, 'hotspot_join_failed')
    throw error
  })
  return receiveOverHotspot(lease)
}
