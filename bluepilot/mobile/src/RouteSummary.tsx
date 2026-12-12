import type { Route, RouteDetails } from './companionApi'
import type { summarizeDriveMetrics } from './routeMetrics'

type LogCoverage = {
  coverage: ReturnType<typeof summarizeDriveMetrics>['coverage']
  total: number
  state: 'idle' | 'loading' | 'complete' | 'failed'
  retry: () => void
}

export function RouteSummary({ details, route, logs }: { details: RouteDetails | null; route: Route; logs?: LogCoverage }) {
  const stats = details?.driveStats
  const matches = [
    ['Distance', details?.distance], ['Average speed', details?.avgSpeed], ['Top speed', details?.topSpeed],
    ['Engaged', stats?.opEngagedPercent != null ? `${stats.opEngagedPercent}%` : undefined],
    ['Alerts', stats?.alertCount], ['Disengagements', stats?.disengagementCount], ['Lane changes', stats?.laneChanges],
    ['Stops', stats?.stops],
    ['Clips', route.segments], ['Storage', details?.size],
  ].filter(([, value]) => value != null && value !== '')
  const partial = logs ? [
    ['Speed and distance', logs.coverage.speed], ['Assist', logs.coverage.assist],
    ['Alerts', logs.coverage.alerts], ['Lane changes', logs.coverage.laneChanges], ['Stops', logs.coverage.stops],
  ].filter(([, count]) => typeof count === 'number' && count > 0 && count < logs.coverage.clips) : []
  return (
    <section className="rd-summary" aria-label="Drive details">
      <h3>Drive details</h3>
      {details?.fingerprint?.carFingerprint && <p>{details.fingerprint.carFingerprint}</p>}
      {(details?.startLocation || details?.endLocation) && (
        <p>{[details.startLocation, details.endLocation].filter(Boolean).join(' → ')}</p>
      )}
      {details?.isPreserved && <p>Preserved recording</p>}
      {logs && <div className="freshness-note">
        {logs.coverage.clips > 0 && <p>Statistics from {logs.coverage.clips} of {logs.total} clips.</p>}
        {partial.length > 0 && <p>{partial.map(([label, count]) => `${label} in ${count} clips`).join(' · ')}</p>}
        {logs.state === 'loading' && <p role="status">Reading recorded logs…</p>}
        {logs.state === 'complete' && logs.coverage.clips === 0 && <p>These clips have no log statistics.</p>}
        {logs.state === 'failed' && <button className="text-button" type="button" onClick={logs.retry}>Retry drive index</button>}
      </div>}
      <dl className="metadata-grid">
        {matches.map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
      </dl>
    </section>
  )
}
