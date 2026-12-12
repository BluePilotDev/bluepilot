import { useEffect, useState } from 'react'
import { ScreenMessage } from './ScreenUI'
import { DEMO_ACCELERATOR_LOGS, demoAcceleratorOverview } from './demoData'
import { METRICS } from './acceleratorOverview'
import type { AcceleratorOverview, AcceleratorTrend, Measure } from './acceleratorOverview'
import { useAcceleratorOverview } from './useAcceleratorOverview'
import type { AcceleratorDiagnostics, AcceleratorLogEntry } from './bigModelDiagnostics'
import type { CompanionConnection } from './bluetooth'

const SOURCES = { jetlink: 'JetLink', chestnut: 'Chestnut' } as const
type Source = keyof typeof SOURCES
const SOURCE_KEYS = ['jetlink', 'chestnut'] as const

const STATES: Record<AcceleratorOverview['state'], string> = {
  ready: 'Ready', preparing: 'Preparing', connecting: 'Waiting for host', reconnecting: 'Reconnecting',
  failed: 'Failed', unavailable: 'Unavailable', off: 'Off', uncompiled: 'Model not compiled',
  disconnected: 'Disconnected', unknown: 'Status unavailable',
}
const GAUGES = ['temperature', 'gpu', 'power'] as const
const number = new Intl.NumberFormat(undefined, { maximumFractionDigits: 2 })

function formatMeasure(key: Measure, raw: number) {
  const value = key === 'voltage' || key === 'current' ? raw / 1000 : raw
  const unit = METRICS[key][1]
  return number.format(value) + (unit === '%' ? '' : ' ') + unit
}

function AcceleratorReadings({ status, trend, demo }: { status: AcceleratorOverview; trend?: AcceleratorTrend | null; demo: boolean }) {
  const current = demo ? status.readings?.values : trend?.points.at(-1)?.values
  const gauges = GAUGES.filter(key => current?.[key] !== undefined)
  const details = (Object.keys(METRICS) as Measure[]).filter(key =>
    current?.[key] !== undefined && !gauges.some(gauge => gauge === key))
  return <section className="device-workspace-card">
    <h3>Accelerator</h3>
    {!current && <p>{status.connected ? 'No fresh readings available while parked.' : 'Waiting for the accelerator to connect.'}</p>}
    {!!gauges.length && <dl className="monitor-gauges">
      {gauges.map(key => {
        const value = current![key]!
        const limit = key === 'power' && current?.powerLimit ? current.powerLimit : METRICS[key][2]
        const history = trend?.points.flatMap(point => point.values[key] === undefined ? [] : [point.values[key]])
        return <div key={key}>
          <dt>{METRICS[key][0]}</dt><dd>{formatMeasure(key, value)}</dd>
          <meter aria-label={METRICS[key][0]} min={0} max={limit} value={value} />
          {history && history.length > 1 && <div className="accelerator-sparkline" role="img"
            aria-label={`${METRICS[key][0]} over the last minute. Range ${formatMeasure(key, Math.min(...history))} to ${formatMeasure(key, Math.max(...history))}.`}>
            {history.map((sample, index) => <span key={index} style={{ height: `${Math.max(4, Math.min(100, sample / limit * 100))}%` }} />)}
          </div>}
        </div>
      })}
    </dl>}
    {!!details.length && <details className="accelerator-details model-readings" open={!gauges.length}>
      <summary><strong>More readings</strong></summary>
      <dl className="key-value">{details.map(key => <div key={key}><dt>{METRICS[key][0]}</dt>
        <dd>{formatMeasure(key, current![key]!)}</dd></div>)}</dl>
    </details>}
  </section>
}

const EMPTY_LOGS: AcceleratorDiagnostics = { revision: 1, logAvailable: true, jetlink: { entries: [], alerts: [] }, chestnut: { entries: [], alerts: [] } }

function LogEntries({ entries, active = false }: { entries: AcceleratorLogEntry[]; active?: boolean }) {
  return <ul className="accelerator-log-entries">
    {entries.map(({ code, severity, message, timestamp }, index) => {
      const date = timestamp === null ? null : new Date(timestamp * 1000)
      return <li key={`${code}-${timestamp}-${index}`} className={severity}>
        <div className="log-entry-meta"><strong>{active ? 'Active alert' : severity === 'error' ? 'Error' : 'Warning'}</strong>
          {date && <time dateTime={date.toISOString()}>{date.toLocaleString(undefined, { month: 'short', day: 'numeric', hour: 'numeric', minute: '2-digit' })}</time>}
        </div>
        <p>{message}</p>
        <code>{code}</code>
      </li>
    })}
  </ul>
}

function AcceleratorLogs({ connection, sample }: { connection: CompanionConnection | null; sample: AcceleratorDiagnostics | null }) {
  const [open, setOpen] = useState(false)
  const [refresh, setRefresh] = useState(0)
  const [filter, setFilter] = useState<Source | 'all'>('all')
  const [result, setResult] = useState<{ connection: CompanionConnection; refresh: number; value?: AcceleratorDiagnostics }>()
  const current = result?.connection === connection ? result : undefined
  const data = sample ?? current?.value
  const loading = !sample && !!connection && current?.refresh !== refresh
  const unavailable = !sample && !!current && !loading && !current.value

  useEffect(() => {
    if (!open || sample || !connection) return
    const task = new AbortController()
    void connection.getAcceleratorDiagnostics(task.signal).then(value => {
      if (!task.signal.aborted) setResult({ connection, refresh, value })
    }, () => {
      if (!task.signal.aborted) setResult({ connection, refresh })
    })
    return () => task.abort()
  }, [connection, open, refresh, sample])

  return <section className="device-workspace-card">
    <details className="accelerator-details" onToggle={event => setOpen(event.currentTarget.open)}>
      <summary><span><strong>Error logs</strong><small>JetLink and Chestnut</small></span></summary>
      <div className="accelerator-log-tools">
        <label>Source<select value={filter} onChange={event => setFilter(event.target.value as typeof filter)}>
          <option value="all">All sources</option>
          {SOURCE_KEYS.map(source => <option key={source} value={source}>{SOURCES[source]}</option>)}
        </select></label>
        {!sample && connection && <button type="button" className="secondary compact" disabled={loading}
                                            onClick={() => setRefresh(value => value + 1)}>Refresh logs</button>}
      </div>
      {loading && <p role="status" className="subtle">Reading error logs over Bluetooth…</p>}
      {unavailable && <p role="status">Couldn’t read error logs. Check the Bluetooth connection and the comma’s BluePilot version, then refresh.</p>}
      {!sample && !connection && <p>Connect to the comma over Bluetooth while parked to read error logs.</p>}
      {data && <div className="accelerator-log-groups">
        {SOURCE_KEYS.filter(source => filter === 'all' || source === filter).map(source => {
          const { alerts, entries } = data[source]
          return <div key={source} className="accelerator-log-group">
            <h3>{SOURCES[source]}</h3>
            {alerts.length > 0 && <LogEntries entries={alerts} active />}
            {entries.length > 0 ? <LogEntries entries={entries} /> :
              <p className="subtle">{data.logAvailable ? 'No recent errors or warnings in the available logs.' : 'Log history unavailable.'}</p>}
          </div>
        })}
      </div>}
    </details>
  </section>
}

export function BigModelScreen({ connection, demo }: { connection: CompanionConnection | null; demo: boolean }) {
  const [source, setSource] = useState<Source | 'none'>('jetlink')
  const current = useAcceleratorOverview(demo ? null : connection)
  const status = demo ? demoAcceleratorOverview(source) : current?.data
  const logs = demo ? source === 'none' ? EMPTY_LOGS : DEMO_ACCELERATOR_LOGS : null
  const accelerator = status?.source === 'jetlink' || status?.source === 'chestnut' ? SOURCES[status.source] : null
  const link = status?.transport === 'ios' ? 'iOS' : status?.usbGeneration ? `USB ${status.usbGeneration}` : 'USB'

  return <div className="device-workspace model-workspace">
    <section className="device-workspace-hero">
      <div className="section-heading">
        <div>
          <h2>Big Model</h2>
          <p>{accelerator ? `${accelerator} · ${link}` : 'JetLink and Chestnut'}</p>
        </div>
        {demo ? <label className="model-demo-source">Demo hardware
          <select value={source} onChange={event => setSource(event.target.value as typeof source)}>
            {SOURCE_KEYS.map(key => <option key={key} value={key}>{SOURCES[key]}</option>)}
            <option value="none">No host</option>
          </select>
        </label> : connection && <span className="device-link-label">Bluetooth connected</span>}
      </div>
    </section>
    <div className="device-workspace-columns model-workspace-summary">
      <section className="device-workspace-card">
        <h3>Driving models</h3>
        {status ? <>
          <dl className="model-roles">
            <div><dt>On-device model <span>{accelerator ? 'Fallback' : 'Selected'}</span></dt><dd>{status.onDevice}</dd></div>
            {accelerator && <div><dt>External model <span>{STATES[status.state]}</span></dt>
              <dd>{status.external ?? 'No model reported'}</dd>
              {status.selectedExternal && <p>Selected model · {status.selectedExternal}</p>}
              {status.progress !== null && <progress aria-label="Big Model preparation" value={status.progress} max={100} />}
            </div>}
          </dl>
          {!accelerator && <p role="status">{status.source === 'none' ?
            'No big model connected. Connect JetLink or Chestnut to use an external model.' : 'Checking for an accelerator…'}</p>}
        </> : <ScreenMessage title={current?.failed ? 'Model status unavailable' : connection ? 'Reading Big Model status…' : 'Comma disconnected'}>
          <p>{current?.failed ? 'Check Bluetooth and the BluePilot version installed on the comma.' :
            connection ? 'Reading the model and accelerator over Bluetooth.' : 'Connect to your parked comma to read model status.'}</p>
        </ScreenMessage>}
      </section>
      {accelerator && status && <AcceleratorReadings status={status} trend={current?.trend} demo={demo} />}
    </div>
    <AcceleratorLogs connection={connection} sample={logs} />
  </div>
}
