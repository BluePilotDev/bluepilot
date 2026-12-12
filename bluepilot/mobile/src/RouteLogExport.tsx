import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { transferAuthorizedClip } from './clipTransfer'
import type { RouteLogFile, RouteLogKind } from './companionApi'
import { downloadRouteLog, shareRouteLog } from './downloads'
import { displayBytes } from './ScreenUI'
import { useTransfers } from './TransferCenter'

const LOG_TYPES = ['qlog', 'rlog'] as const

export function RouteLogExport({ route, clip, connection }: {
  route: string; clip: number; connection: CompanionConnection | null
}) {
  const { run } = useTransfers()
  const [expanded, setExpanded] = useState(false)
  const [attempt, setAttempt] = useState(0)
  const [metadata, setMetadata] = useState<{
    owner: CompanionConnection; attempt: number; files?: Partial<Record<RouteLogKind, RouteLogFile>>
  } | null>(null)
  const [sharing, setSharing] = useState<RouteLogKind | null>(null)
  const [status, setStatus] = useState<{ text: string; error: boolean } | null>(null)
  const shareRequest = useRef<AbortController | null>(null)
  const current = metadata?.owner === connection && metadata.attempt === attempt ? metadata : null

  useEffect(() => {
    if (!connection || !expanded) return
    const request = new AbortController()
    connection.getRouteLogs(route, clip, request.signal).then(files => {
      if (!request.signal.aborted) setMetadata({ owner: connection, attempt, files })
    }).catch(() => {
      if (!request.signal.aborted) setMetadata({ owner: connection, attempt })
    })
    return () => request.abort()
  }, [attempt, clip, connection, expanded, route])

  // Once started, media still needs the paired connection that authorized it.
  useEffect(() => () => shareRequest.current?.abort(), [connection])

  async function share(kind: RouteLogKind, file: RouteLogFile) {
    if (!connection || shareRequest.current) return
    const request = new AbortController()
    shareRequest.current = request
    setSharing(kind)
    setStatus(null)
    const { signal } = request
    try {
      const uri = await run(`${kind} · Clip ${clip + 1}`, () =>
        transferAuthorizedClip(connection, () => connection.authorizeRouteLog(route, clip, kind, signal),
          (grant, timeout) => downloadRouteLog(grant, file, timeout, signal), signal), { logSignal: signal })
      signal.throwIfAborted()
      if (await shareRouteLog(uri, clip)) setStatus({ text: `${kind} shared.`, error: false })
    } catch (cause) {
      if (!signal.aborted) setStatus({ text: cause instanceof Error ? cause.message : 'Could not share this log.', error: true })
    } finally {
      shareRequest.current = null
      setSharing(null)
    }
  }

  const files = current?.files
  return <section className="rd-disclosure" aria-label="Original recording logs">
    <details onToggle={event => setExpanded(event.currentTarget.open)}>
      <summary>Original logs · Clip {clip + 1}</summary>
      <p>Download over Wi-Fi and share the original log. The file can contain GPS and vehicle telemetry.</p>
      {!connection && <p>Connect to your parked comma to share logs.</p>}
      {connection && !current && <p role="status">Checking which logs are available…</p>}
      {current && !files && <p role="status">Could not read log availability over Bluetooth.</p>}
      {files && !files.qlog && !files.rlog && <p>No original logs are available within the 16 MiB transfer limit.</p>}
      {files && LOG_TYPES.some(kind => files[kind]) && <ul className="activity-list">
        {LOG_TYPES.flatMap(kind => {
          const file = files[kind]
          if (!file) return []
          return [<li key={kind}>
            <div><strong>{kind === 'qlog' ? 'Compact log' : 'Full log'}</strong>
              <small>{file.name} · {displayBytes(file.bytes)}</small></div>
            <button type="button" className="secondary compact" disabled={sharing !== null}
              onClick={() => void share(kind, file)}>{sharing === kind ? 'Preparing…' : `Share ${kind}`}</button>
          </li>]
        })}
      </ul>}
      {current && <button type="button" className="text-button" disabled={sharing !== null}
        onClick={() => { setStatus(null); setAttempt(value => value + 1) }}>Refresh logs</button>}
      {status && <p role={status.error ? 'alert' : 'status'} className={status.error ? 'error' : undefined}>{status.text}</p>}
    </details>
  </section>
}
