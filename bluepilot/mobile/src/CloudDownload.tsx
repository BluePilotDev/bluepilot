import { useEffect, useRef, useState } from 'react'
import { CloudSessionExpired, commaRouteEvents, commaVideoFiles, commaVideoSegment } from './commaCloud'
import type { CloudRoute } from './commaCloud'
import { cloudClipInfo } from './cloudTimeline'
import type { CloudSegmentEvents } from './cloudTimeline'
import { saveCloudClip } from './downloads'
import { clock } from './routeTelemetry'
import { useTransfers } from './TransferCenter'

const LINK_REFRESH_MS = 45 * 60_000

export function CloudDownload({ token, route, files, position, onDownloads }: {
  token: string; route: CloudRoute; files: ReadonlyMap<number, CloudSegmentEvents>; position: number; onDownloads: () => void
}) {
  const { run } = useTransfers()
  const [listing, setListing] = useState<{ urls: Map<number, string>; expires: number }>()
  const [number, setNumber] = useState<number>()
  const [busy, setBusy] = useState<'list' | 'save' | null>(null)
  const [status, setStatus] = useState<{ message: string; saved: boolean }>()
  const current = useRef<AbortController | null>(null)

  useEffect(() => () => { current.current?.abort() }, [route.fullname, token])

  const uploaded = [...(listing?.urls.keys() ?? [])].sort((a, b) => a - b)
  const segmentTime = (segment: number) => files.get(segment)?.firstFrame ?? segment * 60

  async function list() {
    if (current.current) return
    const request = new AbortController()
    current.current = request
    setBusy('list')
    setStatus(undefined)
    try {
      const urls = await commaVideoFiles(token, route.fullname)
      request.signal.throwIfAborted()
      const numbers = [...urls.keys()].sort((a, b) => a - b)
      setListing({ urls, expires: Date.now() + LINK_REFRESH_MS })
      setNumber(previous => previous !== undefined && urls.has(previous) ? previous :
        numbers.filter(segment => segmentTime(segment) <= position).at(-1) ?? numbers[0])
    } catch (cause) {
      if (!request.signal.aborted) setStatus({ saved: false, message: cause instanceof CloudSessionExpired ?
        'Reconnect your comma account to download this drive.' :
        cause instanceof Error ? cause.message : 'Could not list the uploaded segments.' })
    } finally {
      if (current.current === request) {
        current.current = null
        if (!request.signal.aborted) setBusy(null)
      }
    }
  }

  async function save() {
    if (current.current || !listing || number === undefined) return
    if (Date.now() >= listing.expires) {
      setStatus({ saved: false, message: 'Refresh the uploaded segments to renew the video links.' })
      return
    }
    const url = listing.urls.get(number)
    if (!url) return
    const last = Math.max(number, route.segment_numbers?.at(-1) ?? 0, uploaded.at(-1) ?? 0)
    const request = new AbortController()
    current.current = request
    setBusy('save')
    setStatus(undefined)
    try {
      const saved = await run(`Uploaded drive · Clip ${number + 1}`, async () => {
        const nearby = [number - 1, number].filter(segment => segment >= 0)
        const missing = nearby.filter(segment => !files.has(segment))
        const [input, loaded] = await Promise.all([
          commaVideoSegment(url), missing.length ? commaRouteEvents(route, missing) : null,
        ])
        request.signal.throwIfAborted()
        const summaries = [...nearby.flatMap(segment => {
          const file = files.get(segment)
          return file ? [file] : []
        }), ...(loaded?.files ?? [])]
        const { prepareCloudVideo } = await import('./cloudVideo')
        const video = await prepareCloudVideo(input, request.signal)
        const info = cloudClipInfo(route, number, last, summaries, video.duration, video.videoStart)
        return saveCloudClip(video.bytes, info, request.signal)
      }, { cloud: true, signal: request.signal })
      request.signal.throwIfAborted()
      const events = saved.events === 1 ? '1 event marker' : `${saved.events} event markers`
      setStatus({ saved: true, message: saved.existing ? 'This clip is already in Downloads.' :
        `Saved to Downloads with ${events}.` })
    } catch (cause) {
      if (!request.signal.aborted) setStatus({ saved: false, message: cause instanceof Error ? cause.message : 'Could not save this clip.' })
    } finally {
      if (current.current === request) {
        current.current = null
        if (!request.signal.aborted) setBusy(null)
      }
    }
  }

  return <details className="rd-disclosure cloud-download" onToggle={event => {
    if (event.currentTarget.open && !listing && !busy && !status) void list()
  }}>
    <summary>Save for offline</summary>
    <p>Save an uploaded road camera segment and its available events in Downloads.</p>
    {uploaded.length > 0 && <label className="field">Uploaded segment
      <select value={number} disabled={busy !== null} onChange={event => { setNumber(Number(event.target.value)); setStatus(undefined) }}>
        {uploaded.map(segment => <option key={segment} value={segment}>Clip {segment + 1} · {clock(segmentTime(segment))}</option>)}
      </select>
    </label>}
    {listing && !uploaded.length && <p>No road camera segments are available to download.</p>}
    <div className="button-row">
      {uploaded.length > 0 && <button type="button" className="compact" disabled={busy !== null}
        onClick={() => void save()}>{busy === 'save' ? 'Saving clip…' : 'Save clip'}</button>}
      <button type="button" className="secondary compact" disabled={busy !== null}
        onClick={() => void list()}>{busy === 'list' ? 'Checking uploads…' : 'Refresh uploaded segments'}</button>
      {status?.saved && <button type="button" className="text-button" onClick={onDownloads}>Open Downloads</button>}
    </div>
    {status && <p role="status">{status.message}</p>}
  </details>
}
