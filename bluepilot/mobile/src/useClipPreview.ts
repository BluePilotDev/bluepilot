import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { CAMERA_NAMES } from './companionApi'
import type { Camera } from './companionApi'
import { transferAuthorizedClip } from './clipTransfer'
import type { ClipTransferStage } from './clipTransfer'
import { loadClipPreview } from './downloads'
import { ClipPreviewCache } from './clipPreviewCache'
import { HotspotJoinError } from './hotspot'
import type { HotspotLease } from './hotspot'
import { ClipNetworkError } from './mediaConnection'
import { useTransfers } from './TransferCenter'

type PreviewStage = ClipTransferStage | 'loading-video'
type LoadState = { key: string; stage: PreviewStage } | { key: string; error: string; wifi: boolean }
type Preload = { key: string; connection: CompanionConnection; request: AbortController; done: Promise<void> }

function authorizePreview(connection: CompanionConnection, number: number, camera: Camera) {
  return camera === 'lq' ? connection.authorizeDownload(number) : connection.authorizeCameraPreview(number, camera)
}

export function useClipPreview(enabled: boolean, number: number | null, camera: Camera, connection: CompanionConnection | null,
                               upcoming?: number, playingUrl?: string) {
  const { run, preload } = useTransfers()
  const [cache] = useState(() => new ClipPreviewCache())
  const hotspot = useRef<{ connection: CompanionConnection; lease: HotspotLease } | null>(null)
  const tail = useRef<Promise<void>>(Promise.resolve())
  const warming = useRef<Preload | null>(null)
  const [state, setState] = useState<LoadState | null>(null)
  const [visible, setVisible] = useState(() => document.visibilityState === 'visible')
  const [retry, setRetry] = useState(0)
  const fetching = enabled && visible
  const key = `${number}:${camera}`
  const file = number === null ? null : cache.get(key)
  const current = useRef({ fetching, key, connection })
  current.current = { fetching, key, connection }

  useEffect(() => {
    const check = () => setVisible(document.visibilityState === 'visible')
    document.addEventListener('visibilitychange', check)
    return () => {
      document.removeEventListener('visibilitychange', check)
      cache.clear()
    }
  }, [cache])

  useEffect(() => {
    if (!fetching) return
    return () => {
      if (hotspot.current && hotspot.current.connection === connection) {
        const closing = hotspot.current.lease.release().catch(() => {})
        hotspot.current = null
        tail.current = Promise.all([tail.current, closing]).then(() => {})
      }
    }
  }, [fetching, connection])

  useEffect(() => {
    if (number === null) return
    if (cache.get(key)) {
      cache.touch(key)
      setState(null)
      return
    }
    if (!fetching || !connection) return
    const request = new AbortController()
    const activePreload = warming.current
    const pending = activePreload?.key === key && activePreload.connection === connection ? activePreload : null
    if (!pending) activePreload?.request.abort()
    setState({ key, stage: 'checking-wifi' })

    tail.current = tail.current.then(async () => {
      const signal = request.signal
      await pending?.done
      if (signal.aborted) return
      if (cache.get(key)) {
        cache.touch(key)
        setState(null)
        return
      }
      try {
        const authorize = () => authorizePreview(connection, number, camera)
        const showStage = (stage: PreviewStage) => {
          if (!signal.aborted) setState({ key, stage })
        }
        const file = await run(`${CAMERA_NAMES[camera]} · Clip ${number + 1}`, () => transferAuthorizedClip(connection, authorize,
          (grant, timeout) => loadClipPreview(grant, timeout, signal, () => showStage('loading-video')), signal, lease => {
            void hotspot.current?.lease.release().catch(() => {})
            hotspot.current = { connection, lease }
          }, showStage),
        { previewSignal: signal })
        if (signal.aborted) {
          await file.release()
          return
        }
        cache.add(key, file)
        setState(null)
      } catch (cause) {
        if (!signal.aborted) setState({ key, error: cause instanceof Error ? cause.message : 'Could not load video.',
          wifi: cause instanceof ClipNetworkError || cause instanceof HotspotJoinError })
      }
    })
    return () => {
      request.abort()
      pending?.request.abort()
      setState(previous => previous?.key === key && 'stage' in previous ? null : previous)
    }
  }, [cache, camera, fetching, key, number, connection, retry, run])

  useEffect(() => {
    if (!fetching || !connection || !file || file.url !== playingUrl || upcoming === undefined || upcoming === number) return
    const nextKey = `${upcoming}:${camera}`
    if (cache.get(nextKey) || warming.current) return
    const request = new AbortController()
    const { signal } = request
    const done = preload(request, async () => {
      signal.throwIfAborted()
      const grant = await authorizePreview(connection, upcoming, camera)
      signal.throwIfAborted()
      const next = await loadClipPreview(grant, 5_000, signal)
      if (signal.aborted) {
        await next.release()
        return
      }
      cache.preload(key, nextKey, next)
    }).finally(() => {
      if (warming.current?.request === request) warming.current = null
    })
    warming.current = { key: nextKey, connection, request, done }
    return () => {
      const target = current.current
      // When playback advances into this clip, its foreground request can share the transfer.
      if (!target.fetching || target.connection !== connection || target.key !== nextKey) request.abort()
    }
  }, [cache, camera, connection, fetching, file, key, number, playingUrl, preload, upcoming])

  const activeState = enabled && state?.key === key ? state : null
  const stage = fetching && activeState && 'stage' in activeState ? activeState.stage : undefined
  return {
    file,
    has: (clip: number, camera: Camera) => cache.get(`${clip}:${camera}`) !== null,
    loading: stage !== undefined,
    stage,
    error: activeState && 'error' in activeState ? activeState.error : '',
    wifiError: activeState && 'error' in activeState && activeState.wifi,
    retry() {
      if (number !== null) cache.remove(key)
      setState(null)
      setRetry(value => value + 1)
    },
  }
}
