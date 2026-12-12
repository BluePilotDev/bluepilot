import { useEffect, useState } from 'react'
import type { AcceleratorOverview, AcceleratorTrend } from './acceleratorOverview'
import type { CompanionConnection } from './bluetooth'
import type { CatalogRoute } from './companionApi'
import { recentWarning, warningTitle } from './companionSupport'
import { demoRecentDrives } from './demoRoutes'

const demoRoad = new URL('./assets/demo-road.jpg', import.meta.url).href
import type { DeviceSnapshot } from './deviceSnapshot'
import { Gauge, Icon, LineChart, Meter, Ring, duration } from './Instruments'
import type { IconName } from './Instruments'
import { readRecentDrives, readRouteThumbnails } from './recentDrives'
import type { RecentDrive } from './recentDrives'
import { recentDriveSummary } from './routeMetrics'
import { durationLabel, parseTime, timeRange } from './routeFormat'
import { average, maximum } from './useDeviceHealth'
import type { DeviceHealthState } from './useDeviceHealth'

const COMMA = '#6cc2ff'
const JETSON = '#a9b8ff'

export type HomeActions = {
  live: () => void; controls: () => void; console: () => void; vehicle: () => void; health: () => void; support: () => void
  drive: (route: CatalogRoute) => void; routes: () => void; connect: () => void
}

type Attention = { title: string; detail: string; open: () => void }

function attention(state: DeviceHealthState, snapshot: DeviceSnapshot | null, actions: HomeActions): Attention | null {
  const health = state.health
  const stopped = health?.processes?.filter(row => row.shouldBeRunning && !row.running) ?? []
  if (stopped.length) {
    return { title: stopped.length === 1 ? `${stopped[0].name} stopped` : `${stopped.length} processes stopped`,
      detail: 'Restart it from Device health', open: actions.health }
  }
  const thermal = health?.device?.thermalStatus
  // cereal's ThermalStatus: ok, overheated, critical (warmDEPRECATED is never sent).
  if (thermal === 'overheated' || thermal === 'critical') {
    return { title: thermal === 'critical' ? 'The comma is critically hot' : 'The comma is overheating',
      detail: 'Check its temperatures in Device health', open: actions.health }
  }
  const data = health?.storage.find(entry => entry.path === '/data')
  if (data && data.total > 0 && data.free / data.total < .1) {
    return { title: 'Storage nearly full', detail: `${Math.round(data.free / data.total * 100)}% free on /data`, open: actions.health }
  }
  const recent = recentWarning(snapshot?.data.warnings, Date.now())
  if (recent) {
    const { warning, age } = recent
    return { title: warning.reason ? warningTitle(warning) : `${warningTitle(warning)} ${warning.level}`,
      detail: age < 60 ? 'Just now' : `${Math.round(age / 60)} min ago`, open: actions.support }
  }
  return null
}

function StatusColumn({ icon, name, color, gauge, bars }: {
  icon: IconName; name: string; color: string; gauge: { value: number | null; max: number; unit: string; label: string }
  bars: { label: string; value: number | null; text?: string }[]
}) {
  return <div className="st-col">
    <div className="st-col-h"><Icon name={icon} size={14} color={color} /><span>{name}</span></div>
    <Gauge {...gauge} color={color} />
    {bars.map(bar => <div key={bar.label}>
      <div className="st-bar"><span>{bar.label}</span><b className="num">{bar.text ?? (bar.value === null ? '—' : `${Math.round(bar.value)}%`)}</b></div>
      <Meter value={bar.value} color={color} />
    </div>)}
  </div>
}

function StatusCard({ state, snapshot, accelerator, link, demo }: {
  state: DeviceHealthState; snapshot: DeviceSnapshot | null; link: string; demo: boolean
  accelerator: { data?: AcceleratorOverview; trend: AcceleratorTrend | null } | null
}) {
  const { health, trend, checkedAt } = state
  const device = health?.device ?? null
  const model = snapshot?.data.model || 'comma'
  const jetson = accelerator?.data?.connected && accelerator.data.source !== 'none' ? accelerator.data : null
  const reading = jetson?.readings?.values
  const data = health?.storage.find(entry => entry.path === '/data')
  const usedPercent = data && data.total > 0 ? (1 - data.free / data.total) * 100 : null
  const panda = health?.pandas[0]
  const ago = checkedAt ? Math.max(0, Math.round((Date.now() - checkedAt) / 1000)) : null
  const jetsonTrend = accelerator?.trend?.points.map(point => point.values.temperature).filter((value): value is number => typeof value === 'number') ?? []
  const memoryPercent = device?.memoryPercent ?? null
  return <section className="gx-panel status" aria-label={`${model} status`}>
    <div className="st-head">
      <div>
        <h2 className="st-title">{!health ? 'Connecting' : health.offroad ? 'Parked' : 'Onroad'}</h2>
        <span className="small mute">{demo ? 'Demo data' : `${link}${ago === null ? '' : ago < 3 ? ' · updated now' : ` · updated ${ago} s ago`}`}</span>
      </div>
      <span className="st-ver"><span className="num">{snapshot?.data.bluepilot || health?.versions.bluepilot || '—'}</span>
        <span className="small mute">BluePilot</span></span>
    </div>
    <div className="st-cols">
      <StatusColumn icon="device" name={model} color={COMMA}
        gauge={{ value: device ? maximum(device.cpuTemp) : null, max: 90, unit: '°C', label: 'CPU temp' }}
        bars={[{ label: 'CPU load', value: device ? average(device.cpu) : null }, { label: 'Memory', value: memoryPercent }]} />
      {jetson ? <StatusColumn icon="chip" name={`Jetson${jetson.transport === 'usb' && jetson.usbGeneration ? ` · USB ${jetson.usbGeneration}` : ''}`}
        color={JETSON}
        gauge={{ value: reading?.temperature ?? null, max: 90, unit: '°C', label: 'GPU temp' }}
        bars={[{ label: 'GPU load', value: reading?.gpu ?? null },
          { label: 'Power', value: reading?.power !== undefined ? reading.power / 25 * 100 : null,
            text: reading?.power !== undefined ? `${reading.power.toFixed(1)} W` : '—' }]} /> :
        <StatusColumn icon="chip" name="GPU and power" color={JETSON}
          gauge={{ value: device ? maximum(device.gpuTemp) : null, max: 90, unit: '°C', label: 'GPU temp' }}
          bars={[{ label: 'GPU load', value: device?.gpuPercent ?? null },
            { label: 'Power', value: device?.powerDraw != null ? device.powerDraw / 10 * 100 : null,
              text: device?.powerDraw != null ? `${device.powerDraw.toFixed(1)} W` : '—' }]} />}
    </div>
    <div className="st-trend">
      <div className="st-trend-h small mute"><span>Temperature · last 2 min</span>
        <span className="lg"><i style={{ background: COMMA }} />comma</span>
        {jetsonTrend.length > 0 && <span className="lg"><i style={{ background: JETSON }} />Jetson</span>}</div>
      <LineChart low={30} high={90} unit="°" mark={75}
        series={[{ values: trend.cpuTemp, color: COMMA }, { values: jetsonTrend.slice(-trend.cpuTemp.length || -24), color: JETSON }]} />
    </div>
    <div className="st-foot">
      <div><Ring percent={usedPercent} size={26} color="var(--gold)" /><span><b className="num">{usedPercent === null ? '—' : `${Math.round(usedPercent)}%`}</b>
        <span className="small mute">storage</span></span></div>
      <div><Ring percent={device?.fanPercent ?? null} size={26} /><span><b className="num">{device?.fanPercent ?? '—'}{device?.fanPercent != null ? '%' : ''}</b>
        <span className="small mute">fan</span></span></div>
      <div><span><b className="num">{duration(health?.uptime ?? snapshot?.data.uptime ?? null)}</b><span className="small mute">uptime</span></span></div>
      <div><span><b className="num">{panda?.voltage != null ? `${panda.voltage.toFixed(1)} V` : '—'}</b><span className="small mute">panda</span></span></div>
    </div>
  </section>
}

function useHomeDrives(identity: string | null, connection: CompanionConnection | null, demo: boolean) {
  const [drives, setDrives] = useState<RecentDrive[] | null>(null)
  const [thumbnails, setThumbnails] = useState<Map<string, string>>(new Map())
  useEffect(() => {
    if (demo) {
      if (!connection) return
      const request = new AbortController()
      void demoRecentDrives(connection, request.signal).then(value => { if (!request.signal.aborted) setDrives(value) }).catch(() => setDrives([]))
      return () => request.abort()
    }
    if (!identity) {
      setDrives([])
      return
    }
    let cancelled = false
    void readRecentDrives(identity).then(value => { if (!cancelled) setDrives(value) })
    void readRouteThumbnails(identity).then(value => { if (!cancelled) setThumbnails(value) })
    return () => { cancelled = true }
  }, [identity, connection, demo])
  return { drives, thumbnails }
}

function DriveCard({ drive, thumbnail, latest, onOpen }: { drive: RecentDrive; thumbnail?: string; latest: boolean; onOpen: () => void }) {
  const summary = recentDriveSummary(drive)
  const start = parseTime(drive.route.timestamp)
  const when = start === null ? drive.route.baseName : `${new Intl.DateTimeFormat(undefined, { month: 'short', day: 'numeric' }).format(start)} · ${
    timeRange(start, summary.duration ? start + summary.duration * 1000 : undefined)}`
  const engaged = summary.engaged
  const image = thumbnail ?? drive.thumbnail
  if (latest) {
    return <button type="button" className="gx-tile drive-big" onClick={onOpen} aria-label={`Latest drive, ${when}`}>
      <span className="db-thumb">{image ? <img src={image} alt="" /> : <Icon name="cam" size={28} color="#5d7096" />}
        <span className="db-when">{when}</span></span>
      <span className="db-stats">
        <span><b className="num">{summary.distance ?? '—'}</b><span className="small mute">distance</span></span>
        <span><b className="num">{summary.duration ? durationLabel(summary.duration, true) : '—'}</b><span className="small mute">time</span></span>
        <span><b className="num accent">{engaged != null ? `${Math.round(engaged)}%` : '—'}</b><span className="small mute">engaged</span></span>
        <span><b className="num">{summary.alerts ?? '—'}</b><span className="small mute">alerts</span></span>
      </span>
      <span className="db-eng"><Meter value={engaged ?? null} /></span>
    </button>
  }
  return <button type="button" className="gx-tile recent-drive" onClick={onOpen}>
    <span className="rd-thumb">{image ? <img src={image} alt="" /> : <Icon name="cam" size={20} color="#5d7096" />}</span>
    <span className="small mute drive-date">{when}</span>
    <span className="num">{summary.distance ?? '—'}</span>
    <Meter value={engaged ?? null} />
    <span className="small mute">{engaged != null ? `${Math.round(engaged)}% engaged` : 'Not measured'}</span>
  </button>
}

/** The paired comma was found on this phone's Wi-Fi network and the person has not chosen whether to use it. */
export type WifiFound = { accept: () => void; decline: () => void }

function WifiFoundCard({ offer }: { offer: WifiFound }) {
  return <section className="gx-panel gx-offline" aria-labelledby="home-wifi">
    <div className="off-head">
      <span className="off-ic"><Icon name="wifi" size={20} color="var(--accent)" /></span>
      <div className="off-text">
        <h2 id="home-wifi">Your comma is on this <span className="nowrap">Wi-Fi</span></h2>
        <p>Routes, clips and downloads load much faster than over Bluetooth.</p>
      </div>
    </div>
    <div className="off-actions">
      <button type="button" className="gx-btn pri" onClick={offer.accept}>Use Wi-Fi</button>
      <button type="button" className="gx-btn" onClick={offer.decline}>Bluetooth only</button>
    </div>
  </section>
}

export function HomeScreen({ state, snapshot, accelerator, connection, identity, link, demo, wifiFound, connecting, actions }: {
  state: DeviceHealthState; snapshot: DeviceSnapshot | null; connection: CompanionConnection | null; identity: string | null
  accelerator: { data?: AcceleratorOverview; trend: AcceleratorTrend | null } | null; link: string; demo: boolean
  wifiFound: WifiFound | null; connecting: boolean; actions: HomeActions
}) {
  const { drives, thumbnails } = useHomeDrives(identity, connection, demo)
  // Readings kept from an earlier connection are not news: the bar shows only what the connected comma reports.
  const alert = connection ? attention(state, snapshot, actions) : null
  const shortcuts: [IconName, string, () => void][] = [
    ['cam', 'Live view', actions.live], ['power', 'Controls', actions.controls], ['term', 'Console', actions.console], ['car', 'Vehicle', actions.vehicle],
  ]
  return <div className="gx-stack home">
    {wifiFound && !demo && <WifiFoundCard offer={wifiFound} />}
    {!connection && !demo && !wifiFound && <section className="gx-panel gx-offline" aria-labelledby="home-offline">
      <div className="off-head">
        <span className="off-ic"><Icon name={identity ? 'bt' : 'device'} size={20} color="var(--accent)" /></span>
        <div className="off-text">
          <h2 id="home-offline">{connecting ? 'Connecting to your comma' : identity ? 'Out of range' : 'Connect to your comma'}</h2>
          <p role={connecting ? 'status' : undefined}>{connecting ? <>Looking for it on <span className="nowrap">Wi-Fi</span> and Bluetooth…</> :
            identity ? <>Move within Bluetooth range of the parked comma, or join its <span className="nowrap">Wi-Fi</span>.</> :
            <>On the parked comma, open <b className="nowrap">Settings › Companion</b> and choose <b>Pair phone</b>.</>}</p>
        </div>
      </div>
      <button type="button" className="gx-btn pri" onClick={actions.connect}>Connection options</button>
    </section>}
    {alert && <button type="button" className="gx-alert" onClick={alert.open}>
      <Icon name="warn" size={18} color="var(--gold)" /><span className="gx-alert-text"><b>{alert.title}</b><span className="small">{alert.detail}</span></span>
      <Icon name="chev" size={16} color="#e8c99a" />
    </button>}
    {(connection || demo) && <StatusCard state={state} snapshot={snapshot} accelerator={accelerator} link={link} demo={demo} />}
    {state.error && !state.health && <p className="error" role="alert">{state.error}</p>}
    <section className="shortcuts" aria-label="Shortcuts">
      {shortcuts.map(([icon, label, open]) => <button key={label} type="button" className="sc" onClick={open}>
        <Icon name={icon} size={21} color="#d6e2f5" stroke={1.8} /><span>{label}</span></button>)}
    </section>
    <section className="drives" aria-labelledby="home-drives">
      <h2 className="gx-h2" id="home-drives">Drives<button type="button" className="gx-link" onClick={actions.routes}>All routes</button></h2>
      {drives === null ? <p className="mute small" role="status">Reading recent drives…</p> : drives.length === 0 ?
        <p className="mute small">Drives you open in Routes appear here.</p> :
        <div className="gx-hs">{drives.map((drive, index) => <DriveCard key={drive.route.baseName} drive={drive} latest={index === 0}
          thumbnail={demo ? demoRoad : thumbnails.get(drive.route.baseName)} onOpen={() => actions.drive(drive.route)} />)}</div>}
    </section>
  </div>
}
