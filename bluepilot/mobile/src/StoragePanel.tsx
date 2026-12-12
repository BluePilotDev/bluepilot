import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { StorageReport } from './companionStorage'
import { DEMO_DOWNLOADS } from './demoData'
import type { DeviceSnapshot } from './deviceSnapshot'
import { downloadLimit, DOWNLOAD_LIMITS, setDownloadLimit } from './downloadLimit'
import { phoneLibraryUsage } from './downloads'
import { displayBytes } from './ScreenUI'

export function StoragePanel({ connection, device, demo, transferring, onDownloads }: {
  connection: CompanionConnection | null; device: DeviceSnapshot | null
  demo: boolean; transferring: boolean; onDownloads: () => void
}) {
  const [phone, setPhone] = useState<{ bytes: number; count: number } | null>(null)
  const [phoneError, setPhoneError] = useState('')
  const [limit, setLimit] = useState(() => downloadLimit(demo))
  const [limitError, setLimitError] = useState('')
  const [received, setReceived] = useState<{ owner: CompanionConnection; report: StorageReport | null } | null>(null)
  const [deviceError, setDeviceError] = useState('')
  const [message, setMessage] = useState('')
  const [clearing, setClearing] = useState(false)
  const [checking, setChecking] = useState(false)
  const [refresh, setRefresh] = useState(0)
  const current = useRef(connection)
  current.current = connection

  useEffect(() => {
    if (transferring) return
    if (demo) {
      setPhone({ count: DEMO_DOWNLOADS.length, bytes: DEMO_DOWNLOADS.reduce((sum, item) => sum + (item.bytes ?? 0), 0) })
      return
    }
    let canceled = false
    setPhoneError('')
    phoneLibraryUsage().then(value => {
      if (!canceled) setPhone(value)
    }).catch(() => {
      if (!canceled) setPhoneError('Could not read download storage on this phone.')
    })
    return () => { canceled = true }
  }, [demo, refresh, transferring])

  useEffect(() => {
    if (!connection) {
      setChecking(false)
      return
    }
    const request = new AbortController()
    setChecking(true)
    setDeviceError('')
    setMessage('')
    connection.getStorage(false, request.signal).then(report => {
      if (!request.signal.aborted) setReceived({ owner: connection, report })
    }).catch(() => {
      if (!request.signal.aborted) setDeviceError('Could not read storage from the comma over Bluetooth.')
    }).finally(() => {
      if (!request.signal.aborted) setChecking(false)
    })
    return () => request.abort()
  }, [connection, refresh])

  const report = received?.owner === connection ? received.report : undefined
  const preview = report?.previews
  const exports = report?.readyExports
  const disk = report?.disk ?? device?.data.storage
  const remaining = limit === null || phone === null ? null : limit - phone.bytes

  function changeLimit(value: string) {
    const selected = value === '' ? null : Number(value)
    try {
      setDownloadLimit(selected, demo)
      setLimit(selected)
      setLimitError('')
    } catch {
      setLimitError('Could not save the download limit.')
    }
  }

  async function clearPreviews() {
    if (!connection || !preview?.count || transferring || checking || clearing) return
    setDeviceError('')
    setMessage('')
    setClearing(true)
    try {
      const report = await connection.getStorage(true)
      if (current.current !== connection) return
      setReceived({ owner: connection, report })
      if (report?.busy) setMessage('A transfer is using the comma. Try again when it finishes.')
      else if (report?.cleared) setMessage(`Released ${displayBytes(report.cleared.bytes)} of ${demo ? 'sample ' : ''}preview memory.`)
    } catch {
      if (current.current === connection) setDeviceError('Could not clear the comma’s preview cache.')
    } finally {
      setClearing(false)
    }
  }

  return <div className="device-workspace storage-workspace">
    <div className="section-heading">
      <h2>Storage</h2>
      <button className="text-button" type="button" disabled={checking || clearing || transferring}
              onClick={() => setRefresh(value => value + 1)}>Refresh</button>
    </div>
    <div className="device-workspace-columns">
      <section className="device-workspace-card" aria-labelledby="phone-storage">
        <h3 id="phone-storage">Phone</h3>
        {phone && <dl className="drive-metrics storage-metrics">
          <div><dt>Download storage used</dt><dd>{displayBytes(phone.bytes)}</dd></div>
          <div><dt>Saved clips</dt><dd>{phone.count}</dd></div>
        </dl>}
        {remaining !== null && limit !== null && <label className="storage-meter">
          <span>{remaining >= 0 ? `${displayBytes(remaining)} left under the download limit` :
            `${displayBytes(-remaining)} over the download limit`}</span>
          <meter min={0} max={limit} value={Math.min(limit, phone?.bytes ?? 0)} />
        </label>}
        {phoneError && <p className="error" role="alert">{phoneError}</p>}
        <label className="field">Download limit
          <select value={limit ?? ''} onChange={event => changeLimit(event.target.value)}>
            <option value="">No limit</option>
            {DOWNLOAD_LIMITS.map(value => <option key={value} value={value}>{displayBytes(value)}</option>)}
          </select>
        </label>
        <p className="freshness-note">Applies when saving a clip or export to this phone.</p>
        {limitError && <p className="error" role="alert">{limitError}</p>}
        <button className="secondary compact" type="button" onClick={onDownloads}>Open Downloads</button>
      </section>
      <section className="device-workspace-card" aria-labelledby="comma-storage">
        <h3 id="comma-storage">Comma</h3>
        {disk && disk.total > 0 && <label className="storage-meter">
          <span>{displayBytes(disk.free)} free of {displayBytes(disk.total)}{!demo && !connection ? ' · last checked' : ''}</span>
          <meter min={0} max={disk.total} value={disk.total - disk.free} />
        </label>}
        {preview && exports && <>
          <dl className="key-value storage-breakdown">
            <div><dt>Ready exports</dt><dd>{exports.count} · {displayBytes(exports.bytes)}</dd></div>
            <div><dt>Preview memory</dt><dd>{displayBytes(preview.bytes)} of {displayBytes(preview.limit)}</dd></div>
          </dl>
          <button className="secondary compact" type="button" disabled={!preview.count || transferring || checking || clearing}
            onClick={() => void clearPreviews()}>{clearing ? 'Clearing…' : 'Clear preview memory'}</button>
        </>}
        {!demo && !connection && <p>Connect to your parked comma to check exports and preview memory.</p>}
        {!demo && !checking && connection && report === null &&
          <p>Update BluePilot on the comma to view exports and preview memory.</p>}
        {checking && <p role="status">Reading storage over Bluetooth…</p>}
        {message && <p role="status">{message}</p>}
        {deviceError && <p className="error" role="alert">{deviceError}</p>}
      </section>
    </div>
  </div>
}
