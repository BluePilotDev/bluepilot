import { useEffect, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { jobText, resetRemoves } from './repairs'
import type { RepairAction, RepairArmed, RepairReply, RepairResult, RepairsStatus } from './repairs'
import { ConfirmAction, ScreenMessage } from './ScreenUI'

const DEMO_PREVIEW: RepairResult = {
  branch: 'bp-dev', url: 'github.com/BluePilotDev/bluepilot', head: '6f251bc0'.padEnd(40, '0'),
  target: '9b22d1a4'.padEnd(40, '0'), ahead: 1, behind: 4, changed: 2, staged: false,
}
export const DEMO_REPAIRS: RepairsStatus = {
  revision: 1, busy: false, prebuilt: false, downloaded: false,
  job: { action: 'preview', state: 'done', step: '', started: null, finished: null, error: '', result: DEMO_PREVIEW },
  actions: { restart_updater: null, ownership: null, discard: 'No update is downloaded.', rebuild: null, reset: null },
}

const TEXT: Record<RepairAction, { title: string; description: string; confirm: string; danger?: true }> = {
  restart_updater: { title: 'Restart updater', description: 'A download in progress starts over.', confirm: 'Restart' },
  ownership: { title: 'Repair file ownership', description: 'Gives files root left in the checkout back to comma, so git and updates work. A downloaded update is removed.',
    confirm: 'Repair' },
  discard: { title: 'Discard downloaded update', description: 'Removes the update waiting to install. The updater downloads it again.',
    confirm: 'Discard', danger: true },
  rebuild: { title: 'Rebuild on next start', description: 'Clears the build and its cache, then reboots. Rebuilding takes several minutes.',
    confirm: 'Rebuild', danger: true },
  reset: { title: 'Reset to origin', description: '', confirm: 'Reset and reboot', danger: true },
}
const ROWS: RepairAction[] = ['restart_updater', 'ownership', 'discard', 'rebuild']
const KEPT = ['settings, drives and logs in /data', 'the GitHub SSH key and the build', 'what’s removed, on a bp-backup branch']
const REFUSED = 'The comma refused. It must be parked and offroad.'

function short(commit?: string) {
  return commit ? commit.slice(0, 7) : 'unknown'
}

function resetDescription(preview: RepairResult) {
  const removes = resetRemoves(preview)
  return [
    `Matches origin/${preview.branch ?? 'this branch'} at ${short(preview.target)}, then reboots.`,
    removes.length ? `Removed: ${removes.join('; ')}.` : 'Nothing is removed: this checkout already matches origin.',
    'Your work is saved on a bp-backup branch first. Settings, drives and the SSH key stay.',
  ].join(' ')
}

/** The Software panel's repairs: each asks to confirm, and the comma refuses it unless it is parked and offroad. */
export function RepairsPanel({ connection, demo, onSubmodules }: {
  connection: CompanionConnection | null; demo: boolean; onSubmodules: () => void
}) {
  const link = connection?.repairs
  const [status, setStatus] = useState<RepairsStatus | null>(demo ? DEMO_REPAIRS : null)
  const [error, setError] = useState('')
  const [busy, setBusy] = useState<RepairAction | 'preview' | null>(null)
  const [confirming, setConfirming] = useState<RepairArmed | null>(null)
  const [result, setResult] = useState<RepairReply | null>(null)
  const [retry, setRetry] = useState(0)
  const confirmation = useRef<HTMLDivElement>(null)
  const running = status?.busy || status?.job?.state === 'running'

  useEffect(() => {
    if (confirming) confirmation.current?.scrollIntoView({ block: 'nearest', behavior: 'smooth' })
  }, [confirming])

  useEffect(() => {
    if (demo || !link) return
    const tasks = new AbortController()
    let timer: ReturnType<typeof setTimeout> | undefined
    async function refresh() {
      if (document.visibilityState !== 'visible') return
      try {
        const value = await link!.get(tasks.signal)
        if (tasks.signal.aborted) return
        setStatus(value)
        setError('')
        timer = setTimeout(() => void refresh(), value.busy || value.job?.state === 'running' ? 1_300 : 3_500)
      } catch {
        if (tasks.signal.aborted) return
        setError('Bluetooth status read failed. Retrying…')
        timer = setTimeout(() => void refresh(), 5_000)
      }
    }
    void refresh()
    return () => { tasks.abort(); clearTimeout(timer) }
  }, [link, demo, retry])

  async function arm(action: RepairAction) {
    setResult(null)
    if (demo) {
      setConfirming({ action, token: 1, expiresIn: 20, ...(action === 'reset' ? { preview: DEMO_PREVIEW } : {}) })
      return
    }
    if (!link) return
    setBusy(action)
    try {
      const armed = await link.arm(action)
      if ('token' in armed) setConfirming(armed)
      else setResult(armed)
    } catch {
      setResult({ action, error: REFUSED })
    } finally {
      setBusy(null)
    }
  }

  async function confirm() {
    if (!confirming) return
    const { action, token } = confirming
    if (demo) {
      setConfirming(null)
      setResult({ action, done: true, detail: 'This action is simulated in demo mode.' })
      return
    }
    if (!link) return
    setBusy(action)
    try {
      setResult(await link.confirm(token))
    } catch {
      setResult({ action, error: REFUSED })
    } finally {
      setConfirming(null)
      setBusy(null)
      setRetry(value => value + 1)
    }
  }

  async function askOrigin() {
    setResult(null)
    if (demo || !link) return
    setBusy('preview')
    try {
      await link.preview()
    } catch {
      setError('The comma refused. It must be parked, with no repair running.')
    } finally {
      setBusy(null)
      setRetry(value => value + 1)
    }
  }

  if (!demo && !link) {
    return <section className="device-workspace-card" aria-label="Repairs">
      <h3>Repairs</h3>
      <ScreenMessage title={connection ? 'Update BluePilot on the comma' : 'Connect to your comma'}>
        <p>{connection ? 'This comma’s BluePilot doesn’t offer repairs over Bluetooth. Use its Software panel’s Repair & Utilities.' :
          'Connect to your parked comma to repair its software.'}</p>
      </ScreenMessage>
    </section>
  }

  const job = status?.job ?? null
  const line = jobText(job)
  const preview = job?.action === 'preview' && job.state === 'done' && status?.actions.reset === null ? job.result : null
  // Asking origin needs what every repair needs: parked, with nothing running. Repair ownership is never unavailable for
  // any other reason.
  const canAsk = Boolean(status && status.actions.ownership === null) && busy === null && confirming === null
  const asking = busy === 'preview' || (job?.action === 'preview' && job.state === 'running')
  const removes = preview ? resetRemoves(preview) : []

  return <>
    <div className="device-workspace-columns">
    <section className="device-workspace-card" aria-label="Repairs">
      <h3>Repairs</h3>
      {!status && <p>{error || 'Reading the repairs over Bluetooth…'}</p>}
      {line && <p role="status" className={job?.state === 'failed' ? 'error' : 'inline-feedback'}>{line}</p>}
      {status && <ul className="device-actions">
        {ROWS.map(action => {
          const reason = status.actions[action]
          return <li key={action}>
            <div><strong>{TEXT[action].title}</strong><small>{reason ?? TEXT[action].description}</small></div>
            <button type="button" className={`secondary compact${TEXT[action].danger ? ' danger' : ''}`}
                    disabled={reason !== null || busy !== null || confirming !== null} onClick={() => void arm(action)}>
              {busy === action ? 'Working…' : TEXT[action].confirm}
            </button>
          </li>
        })}
        <li>
          <div><strong>Sync submodules</strong><small>Each submodule at the commit this build pins.</small></div>
          <button type="button" className="secondary compact" onClick={onSubmodules}>Open</button>
        </li>
      </ul>}
      {error && status && <p className="error" role="status">{error}</p>}
    </section>
    <section className="device-workspace-card" aria-label="Reset to origin">
      <h3>Reset to origin</h3>
      <p>Puts this checkout back on origin’s commit for its branch, then reboots. Local work goes to a bp-backup branch first.</p>
      {asking && <p role="status">Asking origin…</p>}
      {preview && !asking && <>
        <p><strong>origin/{preview.branch} at {short(preview.target)}</strong>{preview.url ? ` · ${preview.url}` : ''}</p>
        <p><strong>Removed:</strong> {removes.length ? removes.join('; ') : 'nothing, this checkout matches origin'}.</p>
        <p><strong>Kept:</strong> {KEPT.join('; ')}.</p>
      </>}
      {status && <div className="button-row">
        <button type="button" className={preview ? 'secondary compact' : 'compact'} disabled={!canAsk || asking}
                onClick={() => void askOrigin()}>{preview ? 'Ask again' : 'Ask origin'}</button>
        {preview && <button type="button" className="secondary compact danger" disabled={status.actions.reset !== null || busy !== null || confirming !== null}
                            onClick={() => void arm('reset')}>{busy === 'reset' ? 'Working…' : 'Reset to origin'}</button>}
      </div>}
      {status && !canAsk && !asking && status.actions.ownership && <p>{status.actions.ownership}</p>}
    </section>
    </div>
    <div ref={confirmation}>
      {confirming && <ConfirmAction title={`${TEXT[confirming.action].title}?`}
        description={confirming.action === 'reset' && confirming.preview ? resetDescription(confirming.preview) : TEXT[confirming.action].description}
        action={TEXT[confirming.action].confirm} busy={busy !== null} onCancel={() => setConfirming(null)} onConfirm={() => void confirm()} />}
      {result && <p className={result.error ? 'error' : 'inline-feedback'} role={result.error ? 'alert' : 'status'}>
        {result.error ?? result.detail ?? 'Done.'}</p>}
    </div>
    {running && !line && <p role="status">A repair or submodule sync is running on the comma.</p>}
  </>
}
