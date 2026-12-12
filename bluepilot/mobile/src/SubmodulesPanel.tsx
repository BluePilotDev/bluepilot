import { useEffect, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { Submodule, SubmoduleJob, SubmoduleListing } from './companionApi'
import { ConfirmAction, ScreenMessage } from './ScreenUI'

const STATES: Record<Submodule['state'], string> = { current: 'Current', differs: 'Out of sync', missing: 'Not downloaded' }

export const DEMO_SUBMODULES: SubmoduleListing = {
  revision: 1,
  job: null,
  submodules: [
    { name: 'panda', path: 'panda', url: 'github.com/BluePilotDev/bluepilot-panda', pinned: '4f1c9a0d2b7e', checkedOut: '4f1c9a0d2b7e', state: 'current', dirty: false, pinnedPresent: true },
    { name: 'opendbc', path: 'opendbc_repo', url: 'github.com/ford-op/opendbc', pinned: '9b2e70c18a44', checkedOut: '61d0e5fa2c93', state: 'differs', dirty: false, pinnedPresent: true },
    { name: 'msgq', path: 'msgq_repo', url: 'github.com/sunnypilot/msgq', pinned: 'c07a1e3b5d22', checkedOut: 'c07a1e3b5d22', state: 'current', dirty: false, pinnedPresent: true },
    { name: 'tinygrad', path: 'tinygrad_repo', url: 'github.com/sunnypilot/tinygrad', pinned: '1a2b3c4d5e6f', checkedOut: '', state: 'missing', dirty: false, pinnedPresent: false },
  ],
}

function jobText(job: SubmoduleJob) {
  const target = job.target === 'all' ? 'all submodules' : job.target
  if (job.state === 'running') return `Syncing ${target}…`
  if (job.state === 'failed') return `Sync of ${target} failed: ${job.error || 'unknown error'}`
  return `Synced ${target}. Restart openpilot on the comma to use it.`
}

/** The comma's submodules: each one's pinned and checked-out commit, and a sync to the pin. */
export function SubmodulesPanel({ connection, demo, canSync }: {
  connection: CompanionConnection | null; demo: boolean; canSync: boolean
}) {
  const [listing, setListing] = useState<SubmoduleListing | null>(demo ? DEMO_SUBMODULES : null)
  const [error, setError] = useState('')
  const [sending, setSending] = useState(false)
  const [confirm, setConfirm] = useState<{ index: number; label: string } | null>(null)
  const [retry, setRetry] = useState(0)
  const supported = demo || Boolean(connection?.getSubmodules)
  const running = listing?.job?.state === 'running'

  useEffect(() => {
    if (demo || !connection?.getSubmodules) return
    const read = connection.getSubmodules
    const tasks = new AbortController()
    let timer: ReturnType<typeof setTimeout> | undefined
    async function refresh() {
      try {
        const value = await read(tasks.signal)
        if (tasks.signal.aborted) return
        setListing(value)
        setError('')
        timer = setTimeout(() => void refresh(), value.job?.state === 'running' ? 1_500 : 6_000)
      } catch (failure) {
        if (tasks.signal.aborted) return
        setError(failure instanceof Error ? failure.message : 'Submodule read failed.')
        timer = setTimeout(() => void refresh(), 6_000)
      }
    }
    void refresh()
    return () => { tasks.abort(); clearTimeout(timer) }
  }, [connection, demo, retry])

  async function sync(index: number) {
    setConfirm(null)
    if (demo) {
      setListing(current => current && {
        ...current,
        job: { state: 'done', target: index ? current.submodules[index - 1].path : 'all', started: 0, finished: 0, error: '' },
        submodules: current.submodules.map((module, i) => index && i !== index - 1 ? module :
          { ...module, checkedOut: module.pinned, state: 'current', pinnedPresent: true }),
      })
      return
    }
    if (!connection?.syncSubmodules) return
    setSending(true)
    try {
      await connection.syncSubmodules(index)
      setError('')
    } catch (failure) {
      setError(failure instanceof Error ? failure.message : 'The comma did not start the sync.')
    } finally {
      setSending(false)
      setRetry(value => value + 1)
    }
  }

  if (!supported) {
    return <ScreenMessage title="Submodules">
      <p>{connection ? 'Update BluePilot on the comma to manage submodules from the app.' : 'Connect to the comma to see its submodules.'}</p>
    </ScreenMessage>
  }

  const modules = listing?.submodules ?? []
  const outOfSync = modules.filter(module => module.state !== 'current').length
  const allowed = canSync && !running && !sending

  return <section className="device-workspace-card submodules" aria-label="Submodules">
    <div className="section-heading">
      <h3>Submodules</h3>
      {listing && <span className="device-link-label">{modules.length - outOfSync} of {modules.length} current</span>}
    </div>
    {!listing && !error && <p>Reading submodules…</p>}
    {listing?.job && <p className={listing.job.state === 'failed' ? 'error' : ''} role="status">{jobText(listing.job)}</p>}
    {error && <p className="error" role="status">{error}</p>}
    {!canSync && listing && <p className="subtle">Park the comma with the updater idle to sync.</p>}
    <ul className="submodule-list">
      {modules.map((module, index) => <li key={module.path}>
        <div className="submodule-heading">
          <strong>{module.path}</strong>
          <span className={`submodule-state ${module.state}`}>{STATES[module.state]}</span>
        </div>
        <span className="submodule-commits">
          {module.state === 'current' ? `at ${module.pinned.slice(0, 8)}` :
            `pin ${module.pinned.slice(0, 8) || '—'} · here ${module.checkedOut.slice(0, 8) || '—'}`}
          {module.dirty && <em> · local changes</em>}
        </span>
        <span className="submodule-url">{module.url}</span>
        {module.state !== 'current' && <button className="secondary compact" type="button" disabled={!allowed}
          onClick={() => setConfirm({ index: index + 1, label: module.path })}>Sync</button>}
      </li>)}
    </ul>
    {confirm ? <ConfirmAction title={`Sync ${confirm.label}?`}
      description={confirm.index ? 'The comma checks out the commit this build pins. Local changes in it may be lost.' :
        'The comma checks out the pinned commit of every submodule. Local changes in them may be lost.'}
      action="Sync" busy={sending} onCancel={() => setConfirm(null)} onConfirm={() => void sync(confirm.index)} /> :
      outOfSync > 0 && <div className="button-row">
        <button className="compact" type="button" disabled={!allowed} onClick={() => setConfirm({ index: 0, label: 'all submodules' })}>Sync all</button>
      </div>}
  </section>
}
