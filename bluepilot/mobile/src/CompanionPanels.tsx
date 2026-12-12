import { useEffect, useRef, useState } from 'react'
import { Capacitor } from '@capacitor/core'
import type { DeviceSnapshot } from './deviceSnapshot'
import type { CompanionConnection } from './bluetooth'
import { phoneSupportLines, supportDeviceLines, warningTitle } from './companionSupport'
import type { CompanionSupport } from './companionSupport'
import { shareTextFile } from './shareTextFile'
import { ScreenMessage, displayBytes } from './ScreenUI'
import { DEMO_SUPPORT } from './demoData'

const dateFormat = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })

export function DeviceDiagnostics({ snapshot, demo, connected, connection, identity, loading, error, onRefresh, title = 'Diagnostics' }: {
  title?: string; snapshot: DeviceSnapshot | null; demo: boolean; connected: boolean; loading: boolean; error: string; onRefresh: () => void
  connection: CompanionConnection | null; identity: string | null
}) {
  const status = snapshot?.data
  const [reportStatus, setReportStatus] = useState('')
  const [sharing, setSharing] = useState(false)
  const [support, setSupport] = useState<{ snapshot: DeviceSnapshot; checkedAt: number; details: CompanionSupport; identity: string } | null>(null)
  const [collecting, setCollecting] = useState(false)
  const supportRequest = useRef<AbortController | null>(null)
  const checkedSupport = support?.snapshot === snapshot && support.identity === identity ? support : null
  const supportDetails = demo ? DEMO_SUPPORT : checkedSupport?.details
  const phoneHistory = demo ? [] : phoneSupportLines(identity)

  useEffect(() => {
    setCollecting(false)
    return () => supportRequest.current?.abort()
  }, [connection, snapshot])

  const allWarnings = status?.warnings?.slice().reverse() ?? []
  const additionalEvents = checkedSupport?.details.events?.filter(event => !allWarnings.some(warning =>
    warning.time === event.time && warning.component === event.component && warning.reason === event.reason)) ?? []
  const report = snapshot && status ? [
    demo ? 'BluePilot Companion sample diagnostic summary' : 'BluePilot Companion diagnostic summary',
    ...(demo ? [] : [`Checked: ${new Date(snapshot.checkedAt).toISOString()}`]),
    `Device: ${status.model}`,
    `BluePilot: ${status.bluepilot || 'unknown'}`,
    `AGNOS: ${status.agnos || 'unknown'}`,
    `Bluetooth radio: ${status.radio ? 'ready' : 'unavailable'}`,
    `Available storage: ${displayBytes(status.storage.free)}`,
    ...(!demo ? [`Phone platform: ${Capacitor.getPlatform()}`] : []),
    ...(status.setupError ? ['Bluetooth setup needs attention'] : []),
    ...(allWarnings.length ? allWarnings.map(entry =>
      `${new Date(entry.time * 1000).toISOString()} · ${warningTitle(entry)} · ${entry.level}${entry.count ? ` · ${entry.count} entries` : ''}`) :
      [status.warnings === null ? 'Bluetooth log unavailable' : 'No Bluetooth warnings since boot']),
    ...(supportDetails ? ['', 'Device support details',
      ...(checkedSupport ? [`Collected: ${new Date(checkedSupport.checkedAt).toISOString()}`] : []),
      ...supportDeviceLines(supportDetails),
      ...(additionalEvents.length ? ['', 'Recent Bluetooth events',
        ...additionalEvents.map(entry =>
          `${new Date(entry.time * 1000).toISOString()} · ${warningTitle(entry)} · ${entry.level}`)] : [])] : []),
    ...(phoneHistory.length ? ['', 'Recent events on this phone', ...phoneHistory] : []),
  ].join('\n') : ''

  async function collectDetails() {
    if (!connection || !snapshot || collecting) return
    const request = new AbortController()
    supportRequest.current = request
    setCollecting(true)
    setReportStatus('')
    try {
      const details = await connection.getSupportDetails(request.signal)
      if (request.signal.aborted) return
      setSupport({ details, identity: connection.identity, snapshot, checkedAt: Date.now() })
    } catch {
      if (!request.signal.aborted) setReportStatus('Could not read device details over Bluetooth. You can still share the summary.')
    } finally {
      if (supportRequest.current === request) {
        supportRequest.current = null
        setCollecting(false)
      }
    }
  }

  async function copyReport() {
    try {
      await navigator.clipboard.writeText(report)
      setReportStatus('Diagnostic summary copied.')
    } catch {
      setReportStatus('Clipboard unavailable. Use Share report to export a copy.')
    }
  }

  async function shareReport() {
    setSharing(true)
    setReportStatus('')
    try {
      if (await shareTextFile('bluepilot-diagnostics.txt', report, 'text/plain;charset=utf-8', 'Share diagnostic summary')) {
        setReportStatus('Diagnostic summary exported.')
      }
    } catch {
      setReportStatus('Could not export the summary. You can still copy it.')
    } finally {
      setSharing(false)
    }
  }

  return <section aria-labelledby="diagnostics-title" className="diagnostic-panel">
    <div className="section-heading">
      <h2 id="diagnostics-title">{title}</h2>
      {!demo && connected && <button className="secondary compact" type="button" disabled={loading}
                                    onClick={onRefresh}>Refresh</button>}
    </div>
    {snapshot && !demo && <p className="freshness-note">
      Last checked {dateFormat.format(snapshot.checkedAt)}{connected ? '' : ' · offline'}
    </p>}
    {!status && !connected && <ScreenMessage title="Connect to your comma">
      <p>Pair with a parked comma to view device health and Bluetooth warnings.</p>
    </ScreenMessage>}
    {status && <>
      <div className="diagnostic-overview">
        <dl className="metadata-grid">
          <div><dt>Device</dt><dd>{status.model}</dd></div>
          <div><dt>Bluetooth</dt><dd>{status.setupError ? 'Needs attention' : status.radio ? 'Ready' : 'Unavailable'}</dd></div>
          <div><dt>BluePilot</dt><dd>{status.bluepilot || 'Unknown'}</dd></div>
          <div><dt>AGNOS</dt><dd>{status.agnos || 'Unknown'}</dd></div>
        </dl>
        {status.storage.total > 0 && <label className="storage-meter">
          <span>{displayBytes(status.storage.free)} free of {displayBytes(status.storage.total)}</span>
          <meter min={0} max={status.storage.total} value={Math.max(0, status.storage.total - status.storage.free)} />
        </label>}
      </div>
      {status.setupError && <p className="error">Open Settings &gt; Companion on the comma to check Bluetooth setup.</p>}
      {status.warnings === null && <p className="freshness-note">Bluetooth history is unavailable.</p>}
      {allWarnings.length > 0 && <details className="diagnostic-report">
        <summary>Bluetooth history <span>{allWarnings.length} {allWarnings.length === 1 ? 'entry' : 'entries'}</span></summary>
        <ul className="activity-list">{allWarnings.map((entry, index) => <li key={`${entry.time}-${entry.component}-${index}`}>
            <div><strong>{warningTitle(entry)}</strong>
              <small>{dateFormat.format(entry.time * 1000)}{entry.count ? ` · ${entry.count} occurrences` : ''}</small>
            </div>
            <span className={`status-label ${entry.level === 'error' ? 'failed' : 'running'}`}>{entry.level}</span>
          </li>)}</ul>
      </details>}
      {demo ? <div className="diagnostic-actions">
        <button className="secondary compact" type="button" disabled={sharing}
                onClick={() => void shareReport()}>Share sample report</button>
        {reportStatus && <p role="status">{reportStatus}</p>}
      </div> : <details className="diagnostic-report">
        <summary>Support report</summary>
        <p>Review service status, Wi-Fi capability, and available JetLink and Chestnut errors before sharing.</p>
        {connection && <button className="secondary compact" type="button" disabled={collecting}
          onClick={() => void collectDetails()}>{collecting ? 'Reading device details…' :
            checkedSupport ? 'Refresh device details' : 'Collect device details'}</button>}
        <details className="support-preview">
          <summary>Preview report</summary>
          <pre>{report}</pre>
        </details>
        <div className="button-row diagnostic-actions">
          <button className="compact" type="button" disabled={sharing} onClick={() => void shareReport()}>Share report</button>
          <button className="secondary compact" type="button" onClick={() => void copyReport()}>Copy report</button>
        </div>
        {reportStatus && <p role="status">{reportStatus}</p>}
      </details>}
    </>}
    {loading && <p role="status">Reading diagnostics over Bluetooth…</p>}
    {error && <p className="error" role="alert">{error}</p>}
  </section>
}
