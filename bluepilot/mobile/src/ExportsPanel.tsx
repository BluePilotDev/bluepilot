import { useEffect, useState } from 'react'
import { CAMERA_NAMES } from './companionApi'
import type { ExportJob } from './companionApi'
import type { CompanionConnection } from './bluetooth'
import { transferAuthorizedClip } from './clipTransfer'
import { saveClip } from './downloads'
import type { SavedClip } from './downloads'
import { exportDrafts, removeExportDraft, savedExportCopy } from './exportDrafts'
import { saveDemoClip } from './demoData'
import { useTransfers } from './TransferCenter'

const LABELS = {
  queued: 'Queued', encoding: 'Rendering', ready: 'Ready', failed: 'Failed', canceled: 'Canceled', saved: 'Saved',
}

function label(job: ExportJob) {
  const clips = job.first === job.last ? `Clip ${job.first + 1}` : `Clips ${job.first + 1}–${job.last + 1}`
  return `${clips} · ${job.onroad ? 'Comma screen' : job.drivingOverlay ? 'Driving overlay' : CAMERA_NAMES[job.camera]}`
}

export function ExportsPanel({ connection, identity, demo, active, saved }: {
  connection: CompanionConnection | null; identity: string | null; demo: boolean; active: boolean; saved: SavedClip[] | null
}) {
  const { run } = useTransfers()
  const [snapshot, setSnapshot] = useState<{ source: CompanionConnection; jobs: ExportJob[]; fresh: boolean } | null>(null)
  const [refresh, setRefresh] = useState(0)
  const [working, setWorking] = useState<number | null>(null)
  const [error, setError] = useState('')
  const drafts = identity ? exportDrafts(identity, demo) : []
  const current = connection && snapshot?.source === connection ? snapshot : null
  const jobs = current?.jobs ?? []
  const outstanding = jobs.filter(job => job.state !== 'saved')

  useEffect(() => {
    if (!active || !connection || working !== null) return
    const linked = connection
    const request = new AbortController()
    const { signal } = request
    let timer: ReturnType<typeof setTimeout> | undefined
    let retryDelay = 1700
    async function read() {
      if (signal.aborted) return
      try {
        const jobs = await linked.getExports(signal)
        if (signal.aborted) return
        setSnapshot({ source: linked, jobs, fresh: true })
        let retryRelease = false
        for (const job of jobs) {
          if (!saved || !['ready', 'saved'].includes(job.state) || savedExportCopy(saved, linked.identity, job) !== 'confirmed') continue
          if (job.state === 'ready') {
            if (job.receipt === undefined) continue
            try {
              await linked.acknowledgeExport(job.receipt, signal)
            } catch {
              if (signal.aborted) return
              retryRelease = true
              continue
            }
            if (signal.aborted) return
            setSnapshot(previous => previous?.source === linked ? { ...previous, jobs: previous.jobs.map(item =>
              item.id === job.id && item.created === job.created ? { ...item, state: 'saved' } : item) } : previous)
          }
          removeExportDraft(linked.identity, demo, job.id)
        }
        retryDelay = retryRelease ? Math.min(12_000, retryDelay * 2) : 1700
        if (retryRelease || jobs.some(job => job.state === 'queued' || job.state === 'encoding')) {
          timer = setTimeout(read, retryDelay)
        }
      } catch {
        if (signal.aborted) return
        setSnapshot(previous => previous?.source === linked ? { ...previous, fresh: false } : previous)
        timer = setTimeout(read, retryDelay)
        retryDelay = Math.min(12_000, retryDelay * 2)
      }
    }
    void read()
    return () => { request.abort(); clearTimeout(timer) }
  }, [active, connection, demo, refresh, saved, working])

  async function act(job: ExportJob, action: 'save' | 'cancel' | 'release') {
    if (!connection || !current?.fresh || working !== null) return
    setWorking(job.id)
    setError('')
    const device = connection.identity
    try {
      if (action === 'save') {
        const local = exportDrafts(device, demo).find(draft => draft.id === job.id)
        const info = {
          ...(local?.info ?? {
            timestamp: new Date(job.created * 1000).toISOString(), metric: false,
            telemetry: { duration: job.duration, events: [], points: [] },
          }),
          number: job.first,
          span: { last: job.last, camera: job.camera, drivingOverlay: job.drivingOverlay ? true as const : undefined,
            onroad: job.onroad ? true as const : undefined },
          export: { device, id: job.id, created: job.receipt !== undefined ? job.created : undefined },
        }
        await run(label(job), async () => {
          if (demo) saveDemoClip(info)
          else await transferAuthorizedClip(connection, () => connection.authorizeExport(job.id),
            (grant, timeout) => saveClip(grant, info, timeout))
        }, { demo })
      } else {
        await connection.finishExport(job.id, action === 'release')
        removeExportDraft(device, demo, job.id)
      }
    } catch (cause) {
      setError(cause instanceof Error ? cause.message : 'Could not update this export.')
    } finally {
      setWorking(null)
      setRefresh(value => value + 1)
    }
  }

  const localOnly = drafts.filter(draft => !jobs.some(job => job.id === draft.id) &&
    !saved?.some(clip => clip.export?.device === identity && clip.export?.id === draft.id))
  if (!outstanding.length && !localOnly.length && !error) return null
  return <section aria-label="Clip exports">
    <div className="section-heading"><h2>Clip exports</h2>
      {connection && <button className="text-button" type="button" onClick={() => setRefresh(value => value + 1)}>Refresh</button>}
    </div>
    {!connection && <p>Reconnect over Bluetooth to check exports on your comma.</p>}
    {connection && current && !current.fresh && <p role="status">Export status is out of date. Retrying over Bluetooth…</p>}
    <ul className="activity-list">
      {outstanding.map(job => {
        const localCopy = connection && saved && savedExportCopy(saved, connection.identity, job)
        const autoRelease = localCopy === 'confirmed' && job.receipt !== undefined
        const disabled = !current?.fresh || working !== null || saved === null
        return <li key={job.id}>
          <div><strong>{label(job)}</strong>
            <small>{job.duration.toFixed(1)}s{job.state === 'failed' ? ' · Try a different range in Make clip.' :
              autoRelease ? ' · Releasing the comma’s copy' : ''}</small></div>
          <span className={`status-label ${job.state === 'failed' ? 'failed' : job.state === 'encoding' ? 'running' : ''}`}>
            {localCopy ? 'Saved on phone' : LABELS[job.state]}
          </span>
          {job.state === 'ready' && !autoRelease && <button type="button" className="secondary compact" disabled={disabled}
            onClick={() => void act(job, localCopy ? 'release' : 'save')}>{working === job.id ? 'Working…' : localCopy ? 'Release device copy' : 'Download MP4'}</button>}
          {(job.state === 'queued' || job.state === 'encoding') && <button type="button" className="text-button"
            disabled={!current?.fresh || working !== null} onClick={() => void act(job, 'cancel')}>Cancel export</button>}
        </li>
      })}
      {localOnly.map(draft => <li key={draft.id}>
        <div><strong>Clip {draft.info.number + 1}</strong><small>{current?.fresh ? 'The comma has no active export for this request.' : 'Waiting for the comma.'}</small></div>
        {current?.fresh && identity && <button type="button" className="text-button" onClick={() => {
          removeExportDraft(identity, demo, draft.id)
          setRefresh(value => value + 1)
        }}>Dismiss</button>}
      </li>)}
    </ul>
    {error && <p className="error" role="alert">{error}</p>}
  </section>
}
