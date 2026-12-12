import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import type { ComponentProps } from 'react'
import './styles/diagnostics.css'
import { DeviceDiagnostics } from './CompanionPanels'
import { Icon } from './Instruments'
import { LogViewer } from './LogViewer'
import { ConfirmAction, ScreenMessage, Segments, displayBytes } from './ScreenUI'
import { parseParamsPage } from './diagnosticsProtocol'
import type { ActionResult, DeviceAction, DeviceHealth, ParamEntry, ProcessRow } from './diagnosticsProtocol'
import type { DiagnosticsLink, DiagnosticsReader } from './diagnosticsTransport'
import type { DeviceHealthState, useDiagnosticsReader } from './useDeviceHealth'

export type DiagnosticsView = 'health' | 'logs' | 'params' | 'actions' | 'support'
type View = DiagnosticsView
const VIEWS = [['health', 'Health'], ['logs', 'Logs'], ['params', 'Params'], ['actions', 'Actions'], ['support', 'Support']] as const

function duration(seconds: number | null) {
  if (seconds === null) return 'Unknown'
  const days = Math.floor(seconds / 86_400), hours = Math.floor(seconds % 86_400 / 3_600), minutes = Math.floor(seconds % 3_600 / 60)
  return days ? `${days} d ${hours} h` : hours ? `${hours} h ${minutes} min` : `${minutes} min`
}

const average = (values: (number | null)[]) => {
  const numbers = values.filter((value): value is number => typeof value === 'number')
  return numbers.length ? numbers.reduce((sum, value) => sum + value, 0) / numbers.length : null
}
const maximum = (values: (number | null)[]) => {
  const numbers = values.filter((value): value is number => typeof value === 'number')
  return numbers.length ? Math.max(...numbers) : null
}
const temp = (value: number | null) => value === null ? '—' : `${value.toFixed(1)} °C`
const count = (value: number | null) => value === null ? '—' : value.toLocaleString()

function processState(row: ProcessRow) {
  if (row.running) return { label: 'Running', tone: 'ready' }
  if (!row.shouldBeRunning) return { label: 'Not needed', tone: 'idle' }
  return { label: row.exitCode ? `Exited ${row.exitCode}` : 'Stopped', tone: 'failed' }
}

function useProcessRestart(link: DiagnosticsLink, health: DeviceHealth | null, onDone: () => void) {
  const [confirming, setConfirming] = useState<{ name: string; token: number } | null>(null)
  const [busy, setBusy] = useState<string | null>(null)
  const [result, setResult] = useState<ActionResult | null>(null)
  const reason = health ? health.actions.restart_process : 'Reading device state…'
  async function arm(name: string) {
    const index = health?.restartable.indexOf(name) ?? -1
    if (index < 0) return
    setBusy(name)
    setResult(null)
    try {
      const armed = await link.arm('restart_process', index)
      if ('token' in armed) setConfirming({ name: armed.process ?? name, token: armed.token })
      else setResult(armed)
    } catch {
      setResult({ action: 'restart_process', error: 'The comma refused. It must be parked and offroad.' })
    } finally {
      setBusy(null)
    }
  }
  async function confirm() {
    if (!confirming) return
    setBusy(confirming.name)
    try {
      setResult(await link.confirm(confirming.token))
      setTimeout(onDone, 2500)
    } catch {
      setResult({ action: 'restart_process', error: 'The comma refused. It must be parked and offroad.' })
    } finally {
      setConfirming(null)
      setBusy(null)
    }
  }
  return { confirming, busy, result, reason, arm, confirm, cancel: () => setConfirming(null) }
}

function HealthPanel({ health, loading, error, onRefresh, link }: {
  health: DeviceHealth | null; loading: boolean; error: string; onRefresh: () => void; link: DiagnosticsLink
}) {
  const [problemsOnly, setProblemsOnly] = useState(false)
  const restart = useProcessRestart(link, health, onRefresh)
  if (!health) return <>{loading ? <p role="status">Reading device health…</p> : null}{error && <p className="error" role="alert">{error}</p>}</>
  const device = health.device
  const processes = health.processes ?? []
  const problems = processes.filter(row => (!row.running && row.shouldBeRunning) || row.restarts > 0)
  const shown = problemsOnly ? problems : processes
  const memoryUsed = health.memory?.total && health.memory.available !== null ? health.memory.total - health.memory.available : null
  return <div className="health-panel">
    <div className="diagnostic-tiles">
      <div><span>State</span><strong>{health.offroad ? 'Offroad' : 'Onroad'}</strong></div>
      <div><span>Uptime</span><strong>{duration(health.uptime)}</strong></div>
      <div><span>CPU</span><strong>{device ? `${Math.round(average(device.cpu) ?? 0)}%` : '—'}</strong>
        <small>load {health.load.map(value => value?.toFixed(2) ?? '—').join(' ')}</small></div>
      <div><span>Memory</span><strong>{device?.memoryPercent ?? '—'}%</strong>
        {memoryUsed !== null && health.memory?.total ? <small>{displayBytes(memoryUsed)} of {displayBytes(health.memory.total)}</small> : null}</div>
      <div><span>Hottest</span><strong>{temp(device?.maxTemp ?? maximum([...(device?.cpuTemp ?? []), ...(device?.gpuTemp ?? [])]))}</strong>
        <small>{device?.thermalStatus ?? 'unknown'}</small></div>
      <div><span>Fan</span><strong>{device?.fanPercent ?? '—'}%</strong>{health.fanRpm ? <small>{health.fanRpm.toLocaleString()} rpm</small> : null}</div>
      <div><span>Power</span><strong>{device?.powerDraw !== null && device?.powerDraw !== undefined ? `${device.powerDraw.toFixed(1)} W` : '—'}</strong></div>
      <div><span>Problems</span><strong className={problems.length ? 'tone-failed' : 'tone-ready'}>{problems.length}</strong>
        <small>processes</small></div>
    </div>

    <details className="diagnostic-block" open>
      <summary>Processes <span>{processes.length}</span></summary>
      {health.processes === null ? <p>The manager is not publishing its state.</p> : <>
        <label className="diagnostic-check"><input type="checkbox" checked={problemsOnly} onChange={event => setProblemsOnly(event.target.checked)} />
          Only stopped or restarted</label>
        <div className="table-scroll"><table className="diagnostic-table">
          <thead><tr><th scope="col">Process</th><th scope="col">State</th><th scope="col">PID</th><th scope="col">Restarts</th>
            <th scope="col"><span className="visually-hidden">Restart</span></th></tr></thead>
          <tbody>{shown.map(row => {
            const state = processState(row)
            const restartable = health.restartable.includes(row.name)
            return <tr key={row.name}><th scope="row">{row.name}</th><td><span className={`tone-${state.tone}`}>{state.label}</span></td>
              <td>{row.pid ?? '—'}</td><td>{row.restarts || '—'}</td>
              <td>{restartable && <button type="button" className="secondary compact process-restart" aria-label={`Restart ${row.name}`}
                disabled={restart.reason !== null || restart.busy !== null || restart.confirming !== null} title={restart.reason ?? undefined}
                onClick={() => void restart.arm(row.name)}>{restart.busy === row.name ? '…' : <Icon name="restart" size={16} />}</button>}</td></tr>
          })}</tbody>
        </table></div>
        {restart.confirming && <div ref={node => node?.scrollIntoView({ block: 'nearest', behavior: 'smooth' })}><ConfirmAction title={`Restart ${restart.confirming.name}?`} busy={restart.busy !== null}
          description="Stops the process and lets the manager start it again. The comma must stay parked." action="Restart"
          onCancel={restart.cancel} onConfirm={() => void restart.confirm()} /></div>}
        {restart.result && <p className={restart.result.error ? 'error' : 'inline-feedback'} role={restart.result.error ? 'alert' : 'status'}>
          {restart.result.error ?? restart.result.detail ?? 'Done.'}</p>}
        <p className="diagnostic-hint">Restarts count the process ID changes this phone saw since Diagnostics opened.
          {restart.reason && health.restartable.length > 0 ? ` ${restart.reason}` : ''}</p>
      </>}
    </details>

    <details className="diagnostic-block" open>
      <summary>Temperatures</summary>
      <dl className="key-value">
        {(device?.cpuTemp ?? []).map((value, index) => <div key={`cpu${index}`}><dt>CPU {index}</dt><dd>{temp(value)}</dd></div>)}
        {(device?.gpuTemp ?? []).map((value, index) => <div key={`gpu${index}`}><dt>GPU {index}</dt><dd>{temp(value)}</dd></div>)}
        <div><dt>Memory</dt><dd>{temp(device?.memoryTemp ?? null)}</dd></div>
      </dl>
    </details>

    <details className="diagnostic-block">
      <summary>Panda and CAN <span>{health.pandas.length}</span></summary>
      {health.pandas.length === 0 ? <p>No panda state yet.</p> : health.pandas.map((panda, index) => <div key={index} className="panda-card">
        <dl className="key-value">
          <div><dt>Panda</dt><dd>{panda.type ?? 'Unknown'}</dd></div>
          <div><dt>Ignition</dt><dd>{panda.ignitionLine || panda.ignitionCan ? 'On' : 'Off'}</dd></div>
          <div><dt>Safety</dt><dd>{panda.safetyModel ?? '—'}{panda.controlsAllowed ? ' · controls allowed' : ''}</dd></div>
          <div><dt>Faults</dt><dd className={panda.faults.length ? 'tone-failed' : ''}>{panda.faults.length ? panda.faults.join(', ') : 'None'}</dd></div>
          <div><dt>Harness</dt><dd>{panda.harness ?? '—'}</dd></div>
          <div><dt>Voltage</dt><dd>{panda.voltage !== null ? `${panda.voltage.toFixed(1)} V` : '—'}</dd></div>
          <div><dt>Heartbeat</dt><dd className={panda.heartbeatLost ? 'tone-failed' : ''}>{panda.heartbeatLost ? 'Lost' : 'OK'}</dd></div>
        </dl>
        <div className="table-scroll"><table className="diagnostic-table">
          <thead><tr><th scope="col">Bus</th><th scope="col">Received</th><th scope="col">Sent</th><th scope="col">Errors</th><th scope="col">State</th></tr></thead>
          <tbody>{panda.can.map(bus => <tr key={bus.bus}><th scope="row">{bus.bus}</th><td>{count(bus.totalRx)}</td><td>{count(bus.totalTx)}</td>
            <td>{count(bus.totalErrors)}</td>
            <td className={bus.busOff ? 'tone-failed' : bus.errorPassive || bus.errorWarning ? 'tone-running' : ''}>
              {bus.busOff ? 'Bus off' : bus.errorPassive ? 'Error passive' : bus.errorWarning ? 'Warning' : 'OK'}</td></tr>)}</tbody>
        </table></div>
      </div>)}
    </details>

    <details className="diagnostic-block">
      <summary>Network and storage</summary>
      <dl className="key-value">
        <div><dt>Wi-Fi</dt><dd>{health.network.wifi}</dd></div>
        <div><dt>Address</dt><dd>{health.network.address ?? '—'}</dd></div>
        <div><dt>Network</dt><dd>{device?.networkType ?? '—'}{device?.networkStrength ? ` · ${device.networkStrength}` : ''}
          {device?.networkMetered ? ' · metered' : ''}</dd></div>
        <div><dt>Hotspot</dt><dd>{health.network.hotspotSupported === null ? '—' : health.network.hotspotSupported ? 'Supported' : 'Unsupported'}</dd></div>
      </dl>
      {health.storage.map(entry => <label key={entry.path} className="storage-meter">
        <span>{entry.path}: {displayBytes(entry.free)} free of {displayBytes(entry.total)}</span>
        <meter min={0} max={entry.total} value={Math.max(0, entry.total - entry.free)} />
      </label>)}
    </details>

    <details className="diagnostic-block">
      <summary>Versions</summary>
      <dl className="key-value">
        <div><dt>BluePilot</dt><dd>{health.versions.bluepilot ?? '—'}</dd></div>
        <div><dt>openpilot</dt><dd>{health.versions.openpilot ?? '—'}</dd></div>
        <div><dt>AGNOS</dt><dd>{health.versions.agnos ?? '—'}</dd></div>
        <div><dt>Branch</dt><dd>{health.versions.branch ?? '—'}</dd></div>
        <div><dt>Commit</dt><dd><code>{health.versions.commit ?? '—'}</code></dd></div>
        <div><dt>Commit date</dt><dd>{health.versions.commitDate ?? '—'}</dd></div>
      </dl>
    </details>
    <div className="button-row">
      <button type="button" className="secondary compact" disabled={loading} onClick={onRefresh}>{loading ? 'Reading…' : 'Refresh now'}</button>
      <span className="diagnostic-hint">Updates every 5 seconds while open.</span>
    </div>
    {error && <p className="error" role="alert">{error}</p>}
  </div>
}

function ParamsPanel({ reader, active }: { reader: DiagnosticsReader; active: boolean }) {
  const [entries, setEntries] = useState<ParamEntry[] | null>(null)
  const [next, setNext] = useState<number | null>(0)
  const [total, setTotal] = useState(0)
  const [filter, setFilter] = useState('')
  const [loading, setLoading] = useState(false)
  const [error, setError] = useState('')

  const load = useCallback(async (offset: number) => {
    setLoading(true)
    setError('')
    try {
      const page = parseParamsPage(await reader.read('params', offset))
      setEntries(previous => offset === 0 ? page.params : [...(previous ?? []), ...page.params])
      setNext(page.nextOffset)
      setTotal(page.total)
    } catch {
      setError('Could not read params from the comma.')
    } finally {
      setLoading(false)
    }
  }, [reader])

  useEffect(() => {
    if (active && entries === null) void load(0)
  }, [active, entries, load])

  const query = filter.trim().toLowerCase()
  const shown = (entries ?? []).filter(entry => !query || entry.key.toLowerCase().includes(query) || entry.value?.toLowerCase().includes(query))
  return <div className="params-panel">
    <p className="diagnostic-hint">Read-only. Change settings under Settings. Values that identify you, the car or an account stay on the comma.</p>
    <input className="log-search" type="search" placeholder="Filter params" aria-label="Filter params" value={filter}
           onChange={event => setFilter(event.target.value)} spellCheck={false} autoCapitalize="none" />
    <dl className="param-list">
      {shown.map(entry => <div key={entry.key}>
        <dt>{entry.key}</dt>
        <dd className={entry.hidden || entry.bytes !== undefined || entry.value === null ? 'muted' : undefined}>
          {entry.hidden ? 'Hidden' : entry.bytes !== undefined ? `${entry.bytes.toLocaleString()} bytes of data` :
            entry.value === null || entry.value === undefined ? 'Not set' : entry.value}
          {entry.length ? <small> ({entry.length.toLocaleString()} characters)</small> : null}
        </dd>
      </div>)}
    </dl>
    <div className="button-row">
      {next !== null && entries !== null && <button type="button" className="secondary compact" disabled={loading}
        onClick={() => void load(next)}>Load more ({(entries?.length ?? 0).toLocaleString()} of {total.toLocaleString()})</button>}
      <button type="button" className="secondary compact" disabled={loading} onClick={() => void load(0)}>Reload</button>
    </div>
    {loading && <p role="status" className="diagnostic-hint">Reading params…</p>}
    {error && <p className="error" role="alert">{error}</p>}
  </div>
}

const ACTION_TEXT: Record<DeviceAction, { title: string; description: string; confirm: string }> = {
  restart_openpilot: { title: 'Restart openpilot', description: 'Restarts the manager and every openpilot process. Bluetooth reconnects once it is back.',
    confirm: 'Restart' },
  restart_ui: { title: 'Restart the UI', description: 'Restarts only the on-screen UI.', confirm: 'Restart UI' },
  reboot: { title: 'Reboot the comma', description: 'Restarts the whole device. Companion reconnects when it is parked again.', confirm: 'Reboot' },
  clear_crashes: { title: 'Clear crash logs', description: 'Deletes the files in the crash log folder. Share any you need first.', confirm: 'Delete' },
  restart_process: { title: 'Restart a process', description: 'Restarts one openpilot process.', confirm: 'Restart' },
}

function ActionsPanel({ link, health, onDone }: { link: DiagnosticsLink; health: DeviceHealth | null; onDone: () => void }) {
  const [confirming, setConfirming] = useState<{ action: DeviceAction; token: number } | null>(null)
  const [busy, setBusy] = useState<DeviceAction | null>(null)
  const [result, setResult] = useState<ActionResult | null>(null)
  const confirmation = useRef<HTMLDivElement>(null)
  useEffect(() => {
    if (confirming) confirmation.current?.scrollIntoView({ block: 'nearest', behavior: 'smooth' })
  }, [confirming])

  async function arm(action: DeviceAction) {
    setBusy(action)
    setResult(null)
    try {
      const armed = await link.arm(action)
      if ('token' in armed) setConfirming({ action, token: armed.token })
      else setResult(armed)
    } catch {
      setResult({ action, error: 'The comma refused. It must be parked and offroad.' })
    } finally {
      setBusy(null)
    }
  }

  async function confirm() {
    if (!confirming) return
    setBusy(confirming.action)
    try {
      setResult(await link.confirm(confirming.token))
      onDone()
    } catch {
      setResult({ action: confirming.action, error: 'The comma refused. It must be parked and offroad.' })
    } finally {
      setConfirming(null)
      setBusy(null)
    }
  }

  return <div className="actions-panel">
    <p className="diagnostic-hint">Each action asks you to confirm, and the comma refuses it unless it is parked and offroad.</p>
    {health && !health.offroad && <ScreenMessage title="The comma is onroad" kind="warning"><p>Device actions are available once it is parked.</p></ScreenMessage>}
    <ul className="device-actions">
      {(Object.keys(ACTION_TEXT) as DeviceAction[]).filter(action => action !== 'restart_process').map(action => {
        const reason = health ? health.actions[action] : 'Reading device state…'
        return <li key={action}>
          <div><strong>{ACTION_TEXT[action].title}</strong><small>{reason ?? ACTION_TEXT[action].description}</small></div>
          <button type="button" className={`secondary compact${action === 'clear_crashes' || action === 'reboot' ? ' danger' : ''}`}
                  disabled={reason !== null || busy !== null || confirming !== null} onClick={() => void arm(action)}>
            {busy === action ? 'Working…' : ACTION_TEXT[action].confirm}
          </button>
        </li>
      })}
    </ul>
    <div ref={confirmation}>{confirming && <ConfirmAction title={`${ACTION_TEXT[confirming.action].title}?`} description={ACTION_TEXT[confirming.action].description}
      action={ACTION_TEXT[confirming.action].confirm} busy={busy !== null} onCancel={() => setConfirming(null)} onConfirm={() => void confirm()} />}</div>
    {result && <p className={result.error ? 'error' : 'inline-feedback'} role={result.error ? 'alert' : 'status'}>
      {result.error ?? result.detail ?? 'Done.'}</p>}
  </div>
}

export function DiagnosticsScreen({ link, demo, support, shared, state, initialView = 'health' }: {
  link: DiagnosticsLink | null; demo: boolean; support: ComponentProps<typeof DeviceDiagnostics>
  shared: ReturnType<typeof useDiagnosticsReader>; state: DeviceHealthState
  /** The section a shortcut opens on (Home's Controls opens Actions). */
  initialView?: View
}) {
  const [view, setView] = useState<View>(link ? initialView : 'support')
  const { reader, fallBack } = shared
  const { health, loading: healthLoading, error: healthError } = state
  const readHealth = state.refresh

  const linkLabel = useMemo(() => !link ? null : !reader ? 'Checking Wi-Fi…' : reader.link === 'wifi' ? 'Wi-Fi' : 'Bluetooth', [link, reader])

  return <section aria-labelledby="diagnostics-tools-title" className="diagnostics-screen">
    <div className="diagnostics-heading">
      <h2 id="diagnostics-tools-title">Diagnostics</h2>
      {linkLabel && <span className={`link-badge${reader?.link === 'wifi' ? ' wifi' : ''}`}
        title={reader?.link === 'wifi' ? 'Logs and health travel over Wi-Fi.' : 'Logs travel over Bluetooth in small pages.'}>
        {linkLabel}</span>}
    </div>
    <Segments label="Diagnostics view" options={link ? VIEWS : VIEWS.filter(([key]) => key === 'support')} value={view} onChange={setView} />
    {!link && !demo && support.connected && <ScreenMessage title="Update BluePilot on the comma">
      <p>This comma does not offer logs, device health or actions to Companion yet.</p>
    </ScreenMessage>}
    {link && !reader && view !== 'support' && <p role="status">Connecting…</p>}
    {link && reader && <>
      <div hidden={view !== 'health'}><HealthPanel health={health} loading={healthLoading} error={healthError} onRefresh={readHealth} link={link} /></div>
      <div hidden={view !== 'logs'}><LogViewer reader={reader} onReaderFailed={fallBack} active={view === 'logs'} /></div>
      {view === 'params' && <ParamsPanel reader={reader} active />}
      {view === 'actions' && <ActionsPanel link={link} health={health} onDone={() => void readHealth()} />}
    </>}
    {view === 'support' && <DeviceDiagnostics {...support} title="Support report" />}
  </section>
}
