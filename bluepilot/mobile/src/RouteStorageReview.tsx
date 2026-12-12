import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { CatalogRoute } from './companionApi'
import type { RouteStorageReview as Review } from './companionStorage'
import { displayBytes } from './ScreenUI'

export function RouteStorageReview({ connection, route }: { connection: CompanionConnection | null; route: CatalogRoute }) {
  const [report, setReport] = useState<Review | null>(null)
  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')
  const request = useRef<AbortController | null>(null)

  useEffect(() => () => request.current?.abort(), [connection, route.catalogIndex, route.baseName])

  async function checkStorage() {
    if (!connection || request.current) return
    const task = request.current = new AbortController()
    setLoading(true)
    setError('')
    try {
      const deadline = Date.now() + 15_000
      do {
        task.signal.throwIfAborted()
        const reply = await connection.getRouteStorage(route, task.signal)
        if (task.signal.aborted) return
        if (!('pending' in reply)) {
          setReport(reply)
          return
        }
        await new Promise(resolve => setTimeout(resolve, 250))
      } while (Date.now() < deadline)
      throw new Error('Storage check timed out. Try again.')
    } catch (cause) {
      if (!task.signal.aborted) setError(cause instanceof Error ? cause.message : 'Could not check recording storage.')
    } finally {
      request.current = null
      setLoading(false)
    }
  }

  const extra = report ? report.sources.reduce((total, item) => total + item.copies, 0) - report.segments : 0
  return <section aria-label="Storage on comma">
    <h3>Storage on comma</h3>
    {report ? <>
      <p>{report.segments} available {report.segments === 1 ? 'segment' : 'segments'}{extra > 0 &&
        ` · ${extra} extra ${extra === 1 ? 'copy' : 'copies'}`}</p>
      {report.sources.length > 0 && <ul className="activity-list">
        {report.sources.map(item => <li key={item.source}>
          <div><strong>{item.source === 'internal' ? 'Internal storage' : 'External storage'}</strong>
            <small>{item.copies} {item.copies === 1 ? 'copy' : 'copies'}{item.locked > 0 && ` · ${item.locked} marked in use`}</small></div>
          <small>{displayBytes(item.bytes)}</small>
        </li>)}
      </ul>}
      {report.partial && <p>Storage changed or could not be read fully.{report.missing > 0 &&
        ` ${report.missing} previously listed ${report.missing === 1 ? 'segment is' : 'segments are'} unavailable.`}</p>}
    </> : <p>Check the copies and file sizes for this drive on the comma.</p>}
    {!connection && <p>{report ? 'Showing the last check. Reconnect to refresh.' : 'Connect to your parked comma to check storage.'}</p>}
    {loading && <p role="status">Checking recording storage over Bluetooth…</p>}
    {error && <p role="alert" className="error">{error}</p>}
    <button className="secondary compact" type="button" disabled={!connection || loading} onClick={() => void checkStorage()}>
      {report ? 'Refresh recording storage' : 'Check recording storage'}
    </button>
  </section>
}
