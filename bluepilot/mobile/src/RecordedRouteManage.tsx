import { useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { ROUTE_STORAGE_LABELS } from './companionApi'
import type { CatalogRoute, RouteOverview } from './companionApi'
import { RouteDetailHeader } from './RouteDetail'
import { RouteRemoval } from './RouteRemoval'
import { RouteStorageReview } from './RouteStorageReview'

/** Cleanup priority, storage and removal for one recording on the comma. */
export function RecordedRouteManage({ connection, ready, route, title, overview, demo, busy, storageKey, onOverview, onBack, onRemoved,
                                      onPartialRemoval }: {
  connection: CompanionConnection | null; ready: boolean; route: CatalogRoute; title: string; overview: RouteOverview | null
  demo: boolean; busy: boolean; storageKey: number; onOverview: (update: (current: RouteOverview | null) => RouteOverview | null) => void
  onBack: () => void; onRemoved?: () => void; onPartialRemoval: () => void
}) {
  const [saving, setSaving] = useState(false)
  const [error, setError] = useState('')
  const keepLonger = overview?.keepLonger

  async function changeRetention(value: boolean) {
    if (!connection || !ready || saving) return
    setSaving(true)
    setError('')
    try {
      await connection.setRouteRetention(route, value)
      onOverview(current => current && { ...current, keepLonger: value })
    } catch {
      setError('Could not confirm the cleanup priority. Reopen the recording to check its current state.')
    } finally {
      setSaving(false)
    }
  }

  return <div className="rd-detail rd-detail-plain">
    <RouteDetailHeader back="Recording" onBack={onBack} title="Manage recording"
                       subtitle={[title, route.storage && ROUTE_STORAGE_LABELS[route.storage]].filter(Boolean).join(' · ')} />
    <div className="rd-manage">
      <section className="rd-panel" aria-label="Cleanup priority">
        <div className="rd-panel-heading"><h3>Cleanup priority</h3>
          {typeof keepLonger === 'boolean' && <span className="status-label" role="status">{keepLonger ? 'Kept longer' : 'Standard'}</span>}
        </div>
        <p>Give every segment of this drive higher priority when the comma frees space. The drive can still age out.</p>
        {typeof keepLonger === 'boolean' ? <button className="secondary compact" type="button"
          disabled={!ready || saving} onClick={() => void changeRetention(!keepLonger)}>
          {saving ? 'Saving…' : keepLonger ? 'Use standard priority' : 'Keep longer on comma'}
        </button> : <p>{ready ? 'Update BluePilot on the comma to change cleanup priority.' :
          'Connect to your parked comma to check cleanup priority.'}</p>}
        {typeof keepLonger === 'boolean' && !ready && <p>Reconnect to change cleanup priority.</p>}
        {error && <p role="alert" className="error">{error}</p>}
      </section>
      {overview?.storageReview && <div className="rd-panel">
        <RouteStorageReview key={storageKey} connection={ready ? connection : null} route={route} />
      </div>}
      {overview?.removalReview && onRemoved && !demo && <div className="rd-panel">
        <RouteRemoval connection={ready && !busy ? connection : null} route={route} onRemoved={onRemoved} onPartial={onPartialRemoval} />
      </div>}
    </div>
  </div>
}
