import { useEffect, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { SoftwareAction, SoftwareSnapshot } from './companionApi'
import type { DeviceSnapshot } from './deviceSnapshot'
import { ConfirmAction, ScreenMessage, Segments, displayBytes } from './ScreenUI'
import { RepairsPanel } from './RepairsPanel'
import { SubmodulesPanel } from './SubmodulesPanel'

const SECTIONS = [['overview', 'Overview'], ['repair', 'Repair'], ['history', 'History'], ['submodules', 'Submodules'], ['build', 'Build details']] as const
const PHASES: Record<SoftwareSnapshot['phase'], string> = {
  idle: 'Updater idle', preparing: 'Preparing updater', checking: 'Checking for updates',
  downloading: 'Downloading BluePilot', applying: 'Preparing the build', lfs: 'Downloading large files',
  agnos: 'Preparing AGNOS', finalizing: 'Finalizing the update',
}
const STEPS: [SoftwareSnapshot['phase'], string][] = [
  ['preparing', 'Prepare'], ['checking', 'Check'], ['downloading', 'Fetch'], ['applying', 'Apply'],
  ['lfs', 'Files'], ['agnos', 'AGNOS'], ['finalizing', 'Finalize'],
]

/** Where the updater is in its run: steps before the current phase are done; a staged build has done them all. */
function PhaseSteps({ value }: { value: SoftwareSnapshot }) {
  const current = value.busy ? STEPS.findIndex(([phase]) => phase === value.phase) : -1
  return <ol className="phase-steps" aria-label="Updater steps">
    {STEPS.map(([phase, label], index) => {
      const state = value.prepared || (current >= 0 && index < current) ? 'done' : index === current ? 'now' : ''
      return <li key={phase} className={state} aria-current={state === 'now' ? 'step' : undefined}><i /><span>{label}</span></li>
    })}
  </ol>
}

function headingTone(value: SoftwareSnapshot | null | undefined) {
  if (!value) return 'idle'
  if (value.failures || !value.running) return 'warn'
  if (value.available || value.prepared || value.busy) return 'info'
  return value.disabled ? 'idle' : 'good'
}

const date = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
const clock = new Intl.DateTimeFormat(undefined, { timeStyle: 'short' })
const REQUEST_WINDOW = 10_000

type RequestAttempt = { action: SoftwareAction; previousAt: number | undefined; until: number; uncertain: boolean }

function receiptReceived(attempt: RequestAttempt, status: SoftwareSnapshot) {
  return status.request?.action === attempt.action && status.request.at !== attempt.previousAt
}

function simulated(stage: SoftwareSnapshot['phase'] | 'available' | 'prepared', percent: number): SoftwareSnapshot {
  const busy = stage !== 'available' && stage !== 'prepared' && stage !== 'idle'
  return {
    revision: 1, installed: { bluepilot: '8.0.0', agnos: '20.6', branch: 'bp-dev', commit: '6f251bc' },
    targetBranch: 'bp-dev', candidateCommit: stage === 'prepared' ? '9b22d1a' : '',
    running: true, disabled: false, busy, phase: busy ? stage : 'idle',
    available: stage === 'available', prepared: stage === 'prepared', failures: 0,
    lastCheck: '2026-05-26T08:14:00', relation: null,
    percent: stage === 'downloading' ? percent : null,
    doneBytes: stage === 'downloading' ? percent * 1_250_000 : null,
    rate: stage === 'downloading' ? 8_600_000 : null, agnosTarget: null,
    actions: { check: !busy, download: stage === 'available' },
    history: [
      ...(stage === 'prepared' ? [{ time: 1779797880, label: 'Update prepared' }] : []),
      ...(stage === 'prepared' || stage === 'available' ? [{ time: 1779797640, label: 'Update found' }] : []),
      { time: 1779700800, label: 'Update installed' },
    ],
  }
}

function phaseTitle(value: SoftwareSnapshot) {
  if (value.disabled) return 'Updates paused'
  if (!value.running) return 'Updater unavailable'
  if (value.busy) return PHASES[value.phase] ?? 'Updater working'
  if (value.prepared) return 'Ready to install'
  if (value.failures) return 'Last update attempt failed'
  if (value.available) return 'Update available'
  if (value.relation === 'kept_local') return 'Local build kept'
  const switching = value.targetBranch && value.installed.branch && value.targetBranch !== value.installed.branch
  return value.lastCheck && !switching ? 'Up to date' : 'Check for updates'
}

export function SoftwareScreen({ connection, demo, device }: {
  connection: CompanionConnection | null; demo: boolean; device: DeviceSnapshot | null
}) {
  const [view, setView] = useState<(typeof SECTIONS)[number][0]>('overview')
  const [received, setReceived] = useState<{ owner: CompanionConnection; value: SoftwareSnapshot; at: number } | null>(null)
  const [stage, setStage] = useState<SoftwareSnapshot['phase'] | 'available' | 'prepared'>('idle')
  const [percent, setPercent] = useState(0)
  const [checking, setChecking] = useState(false)
  const [attempt, setAttempt] = useState<RequestAttempt | null>(null)
  const [confirming, setConfirming] = useState(false)
  const [pollError, setPollError] = useState('')
  const [retry, setRetry] = useState(0)
  const value = demo ? simulated(stage, percent) : received?.value ?? null
  const fresh = demo || Boolean(connection && received?.owner === connection && !pollError)

  useEffect(() => {
    if (!demo) return
    if (stage === 'checking' || stage === 'finalizing') {
      const timer = setTimeout(() => setStage(stage === 'checking' ? 'available' : 'prepared'), 800)
      return () => clearTimeout(timer)
    }
    if (stage === 'downloading') {
      const timer = setTimeout(() => {
        if (percent >= 100) setStage('finalizing')
        else setPercent(current => Math.min(100, current + 17))
      }, 560)
      return () => clearTimeout(timer)
    }
  }, [demo, percent, stage])

  useEffect(() => {
    if (!connection || demo) return
    const activeConnection = connection
    const tasks = new AbortController()
    let timer: ReturnType<typeof setTimeout> | undefined
    let retryDelay = 1_500
    async function refresh() {
      if (document.visibilityState !== 'visible') return
      try {
        const value = await activeConnection.getSoftware(tasks.signal)
        if (tasks.signal.aborted) return
        setReceived({ owner: activeConnection, value, at: Date.now() })
        setPollError('')
        retryDelay = 1_500
        setAttempt(previous => {
          if (!previous || receiptReceived(previous, value)) return null
          if (!previous.uncertain && (value.busy || Date.now() >= previous.until)) return null
          return previous.until && Date.now() >= previous.until ? { ...previous, until: 0 } : previous
        })
        timer = setTimeout(() => void refresh(), value.busy || value.request?.waiting ? 1_300 : 3_500)
      } catch {
        if (tasks.signal.aborted) return
        setPollError('Bluetooth status read failed. Retrying…')
        timer = setTimeout(() => void refresh(), retryDelay)
        retryDelay = Math.min(10_000, retryDelay * 2)
      }
    }

    function visibility() {
      clearTimeout(timer)
      if (document.visibilityState === 'visible') setRetry(value => value + 1)
      else tasks.abort()
    }

    document.addEventListener('visibilitychange', visibility)
    if (document.visibilityState === 'visible') void refresh()
    return () => {
      document.removeEventListener('visibilitychange', visibility)
      tasks.abort()
      clearTimeout(timer)
    }
  }, [connection, demo, retry])

  const waiting = Boolean(attempt?.until && Date.now() < attempt.until)
  async function request(action: SoftwareAction) {
    if (!fresh || checking || waiting || !value?.actions[action]) return
    setConfirming(false)
    if (demo) {
      setPercent(0)
      setStage(action === 'check' ? 'checking' : 'downloading')
      return
    }
    if (!connection) return
    const sent = { action, previousAt: value.request?.at, until: Date.now() + REQUEST_WINDOW, uncertain: false }
    setChecking(true)
    setAttempt(sent)
    try {
      await connection.requestSoftware(action)
    } catch {
      setAttempt({ ...sent, uncertain: true })
    } finally {
      setChecking(false)
      setRetry(value => value + 1)
    }
  }

  const installed = value?.installed ?? device?.data
  const busy = checking || waiting || value?.busy
  const actions = fresh && !busy
  const heading = checking ? 'Sending request…' : value ? phaseTitle(value) : 'Software on your comma'
  const facts = value?.installed
  const history = value?.history ?? []
  const canDownload = actions && Boolean(value?.actions.download)

  useEffect(() => {
    if (!canDownload) setConfirming(false)
  }, [canDownload])

  return <div className="device-workspace software-workspace">
    <section className="device-workspace-hero" aria-label="Software overview">
      <div className="section-heading">
        <h2>Software</h2>
        <span className="device-link-label">{demo ? 'Demo' : fresh ? (connection?.transport === 'wifi' ? 'Wi-Fi' : 'Bluetooth') : connection ? 'Refreshing' : 'Offline'}</span>
      </div>
      {installed && <dl className="drive-metrics">
        <div><dt>BluePilot</dt><dd>{installed.bluepilot || 'Unknown'}</dd></div>
        <div><dt>AGNOS</dt><dd>{installed.agnos || 'Unknown'}</dd></div>
        {facts?.branch && <div><dt>Branch</dt><dd>{facts.branch}</dd></div>}
      </dl>}
    </section>
    <Segments label="Software section" options={SECTIONS} value={view} onChange={setView} />
    {view === 'overview' && <div className="device-workspace-columns">
      <section className="device-workspace-card" aria-label="Updates">
        <div className="section-heading">
          <h3><span className={`tone ${headingTone(value)}`}>{heading}</span></h3>
          {connection && !demo && <button className="text-button" type="button" onClick={() => setRetry(value => value + 1)}>Refresh</button>}
        </div>
        {!fresh && <p>{received ? `Last read at ${clock.format(received.at)}.` :
          connection ? 'Reading the updater over Bluetooth…' : 'Connect to your parked comma to manage software.'}</p>}
        {value && <PhaseSteps value={value} />}
        {fresh && value?.busy && <>
          <progress aria-label="Update progress" max={100} value={value.percent ?? undefined} />
          <p>{[
            value.percent !== null && `${Math.round(value.percent)}%`,
            value.doneBytes !== null && displayBytes(value.doneBytes),
            value.rate !== null && `${displayBytes(value.rate)}/s`,
            value.agnosTarget && `AGNOS ${value.agnosTarget}`,
          ].filter(Boolean).join(' · ') || 'Waiting for progress from the updater.'}</p>
        </>}
        {fresh && value?.prepared && <p>{demo ? 'The sample build has been staged.' : 'Review the staged update and install it from the comma’s Software panel.'}</p>}
        {fresh && value?.relation === 'diverged' && value.available && <p>The available build will replace local commits when installed.</p>}
        {attempt?.uncertain && <p className="error" role="status">Bluetooth did not confirm the request. Check the updater status before trying again.</p>}
        {waiting && !checking && !attempt?.uncertain && <p role="status">Request sent. Waiting for updated status…</p>}
        {value?.request && <p role="status">
          {value.request.action === 'check' ? 'Update check' : 'Download'} requested {date.format(value.request.at * 1000)}.
        </p>}
        {pollError && <p className="error" role="status">{pollError}</p>}
        {!confirming && value && <div className="button-row">
          {value.actions.download && <button className="compact" type="button" disabled={!actions}
                                             onClick={() => setConfirming(true)}>{demo ? 'Prepare demo update' : 'Download update'}</button>}
          {value.actions.check && <button className="secondary compact" type="button" disabled={!actions}
                                          onClick={() => void request('check')}>Check for updates</button>}
        </div>}
        {confirming && <ConfirmAction title={demo ? 'Prepare the demo update?' : 'Download and prepare the update?'}
          description={demo ? 'This action is simulated in demo mode.' :
            'The comma downloads and prepares the build using its internet connection. Its updater may also stage the matching AGNOS version.'}
          action={demo ? 'Prepare update' : 'Start download'} busy={!actions}
          onCancel={() => setConfirming(false)} onConfirm={() => void request('download')} />}
      </section>
      <section className="device-workspace-card" aria-label="Latest activity">
        <h3>Latest activity</h3>
        <UpdateHistory events={history.slice(0, 3)} />
        {history.length > 3 && <button className="text-button" type="button" onClick={() => setView('history')}>See update history</button>}
      </section>
    </div>}
    {view === 'history' && <section className="device-workspace-card"><h3>Update history</h3><UpdateHistory events={history} /></section>}
    {view === 'repair' && <RepairsPanel connection={connection} demo={demo} onSubmodules={() => setView('submodules')} />}
    {view === 'submodules' && <SubmodulesPanel connection={connection} demo={demo} canSync={demo || (fresh && !value?.busy)} />}
    {view === 'build' && <section className="device-workspace-card">
      <h3>Build details</h3>
      <dl className="key-value">
        <div><dt>Installed commit</dt><dd>{facts?.commit || 'Unavailable'}</dd></div>
        <div><dt>Update branch</dt><dd>{value?.targetBranch || facts?.branch || 'Unavailable'}</dd></div>
        {value?.candidateCommit && <div><dt>Staged commit</dt><dd>{value.candidateCommit}</dd></div>}
        <div><dt>Last successful check</dt><dd>{value?.lastCheck && Number.isFinite(Date.parse(value.lastCheck)) ? date.format(Date.parse(value.lastCheck)) : 'Unavailable'}</dd></div>
        <div><dt>Updater</dt><dd>{value ? value.disabled ? 'Paused' : value.running ? 'Running' : 'Unavailable' : 'Unknown'}</dd></div>
      </dl>
      <ScreenMessage title="Software management">
        <p>Use the comma’s Software panel to change branches or install and reboot. Repairs are under Repair.</p>
      </ScreenMessage>
    </section>}
  </div>
}

function UpdateHistory({ events }: { events: SoftwareSnapshot['history'] }) {
  if (!events.length) return <p>No update events available.</p>
  return <ul className="monitor-history">
    {events.map((event, index) => <li key={index}><span>{event.label}</span><time>{date.format(event.time * 1000)}</time></li>)}
  </ul>
}
