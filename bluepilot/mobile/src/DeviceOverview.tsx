import type { ReactNode } from 'react'
import type { CalibrationInfo, DeviceHealth } from './diagnosticsProtocol'
import type { DeviceSnapshot } from './deviceSnapshot'
import { Icon, LineChart, Ring, clamp, duration } from './Instruments'
import type { IconName } from './Instruments'
import { displayBytes } from './ScreenUI'
import { average, maximum } from './useDeviceHealth'
import type { DeviceHealthState } from './useDeviceHealth'

const CORE_COLORS = ['#6cc2ff', '#6cc2ff', '#6cc2ff', '#6cc2ff', '#a9b8ff', '#a9b8ff', '#a9b8ff', '#a9b8ff']
const temp = (value: number | null | undefined) => value == null ? '—' : `${Math.round(value)}°`
const fixed = (value: number | null | undefined, digits = 1, unit = '') => value == null ? '—' : `${value.toFixed(digits)}${unit}`

export function SectionHead({ icon, title, detail }: { icon: IconName; title: string; detail?: ReactNode }) {
  return <div className="sec-h"><span><Icon name={icon} size={17} color="#9fcbed" />{title}</span>{detail && <small>{detail}</small>}</div>
}

function RangeBar({ label, value, limits }: { label: string; value: number | null; limits: (number | null)[] | undefined }) {
  const [low, high] = limits && limits[0] != null && limits[1] != null ? [limits[0], limits[1]] : [-5, 5]
  const position = value === null ? null : clamp((value - low) / (high - low), 0, 1) * 100
  const outside = value !== null && (value < low || value > high)
  return <div className="rb">
    <div className="rb-h"><span>{label}</span><b className={outside ? 'tone-failed' : ''}>{fixed(value, 2, '°')}</b></div>
    <div className="rb-t">{position !== null && <i style={{ left: `calc(${position}% - 1.5px)` }} />}</div>
    <div className="rb-s"><span>{fixed(low, 1, '°')}</span><span>0°</span><span>{fixed(high, 1, '°')}</span></div>
  </div>
}

const CAL_LABELS: Record<NonNullable<CalibrationInfo['status']>, string> = {
  uncalibrated: 'Calibrating', calibrated: 'Calibrated', invalid: 'Out of range', recalibrating: 'Recalibrating',
}

export function MountLevel({ calibration }: { calibration: CalibrationInfo | null }) {
  if (!calibration) {
    return <section className="gx-panel lvl"><SectionHead icon="level" title="Mount and level" />
      <p className="mute small">No calibration yet. The comma calibrates during the first few minutes of driving.</p></section>
  }
  const tone = calibration.status === 'calibrated' ? 'good' : calibration.status === 'invalid' ? 'bad' : 'warn'
  return <section className="gx-panel lvl" aria-label="Mount and level">
    <SectionHead icon="level" title="Mount and level"
      detail={<span className={`tone ${tone}`}>{calibration.status ? CAL_LABELS[calibration.status] : 'Unknown'}
        {calibration.status !== 'calibrated' && calibration.percent != null ? ` ${calibration.percent}%` : ''}</span>} />
    <div className="rbs">
      <RangeBar label="Pitch" value={calibration.pitch} limits={calibration.limits?.pitch} />
      <RangeBar label="Yaw" value={calibration.yaw} limits={calibration.limits?.yaw} />
    </div>
    <div className="lvl-foot">
      <div><b className="num">{fixed(calibration.roll, 1, '°')}</b><span className="small mute">roll</span></div>
      <div><b className="num">{calibration.height != null ? `${calibration.height.toFixed(2)} m` : '—'}</b><span className="small mute">camera height</span></div>
      <div><b className="num">{calibration.validBlocks ?? '—'}</b><span className="small mute">valid blocks</span></div>
    </div>
    <p className="mute small">{calibration.source === 'live' ? 'Live from calibration while driving.' :
      'Saved from the last drive. These update live while the car is on.'} The bar marks the range openpilot accepts.</p>
  </section>
}

function Identity({ health, snapshot, link }: { health: DeviceHealth | null; snapshot: DeviceSnapshot | null; link: string }) {
  const versions = health?.versions
  const panda = health?.pandas[0]
  const facts: [string, string][] = [
    ['Uptime', duration(health?.uptime ?? snapshot?.data.uptime ?? null)],
    ['Link', link],
    ['IP address', health?.network.address ?? '—'],
    ['Branch', versions?.branch ?? '—'],
    ['Commit', versions?.commit ?? '—'],
    ['Panda', panda ? `${panda.type ?? 'panda'}${panda.heartbeatLost ? ' · lost' : ''}` : '—'],
  ]
  return <section className="gx-panel dv-id" aria-label="comma device">
    <div className="dv-head"><span className="dv-ic"><Icon name="device" size={22} color="#cfe2ff" stroke={1.8} /></span>
      <div><div className="dv-name">{snapshot?.data.model || 'comma'}</div>
        <div className="small mute">BluePilot {snapshot?.data.bluepilot || versions?.bluepilot || '—'} · AGNOS {snapshot?.data.agnos || versions?.agnos || '—'}</div></div>
      <span className={`tone ${health ? 'good' : 'idle'}`}>{health ? health.offroad ? 'Parked' : 'Onroad' : 'Reading'}</span></div>
    <div className="dv-facts">{facts.map(([label, value]) => <div key={label}><span className="small mute">{label}</span><b>{value}</b></div>)}</div>
  </section>
}

function Thermals({ state }: { state: DeviceHealthState }) {
  const device = state.health?.device
  const sensors: [string, number | null, string][] = [
    ['CPU', device ? maximum(device.cpuTemp) : null, '#6cc2ff'],
    ['GPU', device ? maximum(device.gpuTemp) : null, '#a9b8ff'],
    ['Memory', device?.memoryTemp ?? null, '#6fe0b8'],
    ['Max', device?.maxTemp ?? null, '#f8c77e'],
  ]
  return <section className="gx-panel" aria-label="Temperatures">
    <SectionHead icon="thermo" title="Temperatures" detail={device?.thermalStatus ? `thermal ${device.thermalStatus}` : undefined} />
    <div className="sens">{sensors.map(([label, value, color]) => <div key={label}><i style={{ background: color }} />
      <b className="num">{temp(value)}</b><span className="small mute">{label}</span></div>)}</div>
    <LineChart low={30} high={90} unit="°" mark={75} height={84}
      series={[{ values: state.trend.cpuTemp, color: '#6cc2ff' }]} />
    <div className="fanrow"><Ring percent={device?.fanPercent ?? null} size={30} /><span className="grow">Fan</span>
      <b className="num">{device?.fanPercent ?? '—'}%</b>{state.health?.fanRpm ? <span className="small mute">{state.health.fanRpm.toLocaleString()} rpm</span> : null}</div>
  </section>
}

function Processor({ health }: { health: DeviceHealth | null }) {
  const device = health?.device
  const cores = device?.cpu ?? []
  const memory = health?.memory
  const used = memory?.total && memory.available != null ? memory.total - memory.available : null
  const usedPercent = used !== null && memory?.total ? used / memory.total * 100 : device?.memoryPercent ?? null
  return <section className="gx-panel" aria-label="Processor and memory">
    <SectionHead icon="chip" title="Processor" detail={device ? `${Math.round(average(cores) ?? 0)}% avg · load ${health?.load[0]?.toFixed(2) ?? '—'}` : undefined} />
    <div className="cores">{(cores.length ? cores : Array<number>(8).fill(0)).map((value, index) => <div key={index}>
      <span className="core"><i style={{ height: `${clamp(value, 0, 100)}%`, background: CORE_COLORS[index % 8] }} /></span>
      <span className="small mute">{cores.length ? `${value}%` : '—'}</span></div>)}</div>
    <div className="memh small"><span>Memory</span><b className="num">{used !== null && memory?.total ? `${displayBytes(used)} of ${displayBytes(memory.total)}` :
      usedPercent !== null ? `${usedPercent}%` : '—'}</b></div>
    <div className="stack" aria-hidden="true"><i style={{ flex: usedPercent ?? 0, background: '#6cc2ff' }} />
      <i style={{ flex: 100 - (usedPercent ?? 0), background: 'rgba(255,255,255,.08)' }} /></div>
    <div className="pw4">
      <div><b className="num">{device?.gpuPercent != null ? `${device.gpuPercent}%` : '—'}</b><span className="small mute">GPU</span></div>
      <div><b className="num">{fixed(device?.powerDraw, 1, ' W')}</b><span className="small mute">power</span></div>
      <div><b className="num">{health?.model?.executionMs != null ? `${health.model.executionMs} ms` : '—'}</b><span className="small mute">model</span></div>
      <div><b className="num">{health?.model?.frameDrop != null ? `${health.model.frameDrop}%` : '—'}</b><span className="small mute">dropped</span></div>
    </div>
    {!health?.model && <p className="mute small">Model timing shows while the car is on.</p>}
  </section>
}

function Storage({ health, snapshot }: { health: DeviceHealth | null; snapshot: DeviceSnapshot | null }) {
  const entries = health?.storage ?? (snapshot ? [{ path: '/data', ...snapshot.data.storage }] : [])
  const labels: Record<string, string> = { '/data': 'Recordings and data', '/': 'System', external: 'External drive' }
  return <section className="gx-panel" aria-label="Storage">
    <SectionHead icon="disk" title="Storage" />
    <div className="stor-list">{entries.map(entry => {
      const used = entry.total > 0 ? (1 - entry.free / entry.total) * 100 : null
      return <div key={entry.path} className="stor">
        <Ring percent={used} size={40} color={used !== null && used > 90 ? 'var(--rose)' : 'var(--gold)'} />
        <span className="grow"><b>{labels[entry.path] ?? entry.path}</b><span className="small mute">{displayBytes(entry.free)} free of {displayBytes(entry.total)}</span></span>
        <b className="num">{used === null ? '—' : `${Math.round(used)}%`}</b>
      </div>
    })}</div>
  </section>
}

export type DeviceToolLink = { icon: IconName; title: string; detail: string; open: () => void }

export function DeviceOverview({ state, snapshot, link, tools }: {
  state: DeviceHealthState; snapshot: DeviceSnapshot | null; link: string; tools: DeviceToolLink[]
}) {
  const health = state.health
  return <div className="gx-stack device">
    <Identity health={health} snapshot={snapshot} link={link} />
    <nav className="gx-list" aria-label="Device tools">
      {tools.map(tool => <button key={tool.title} type="button" className="kv-row" onClick={tool.open}>
        <span className="kv-ic"><Icon name={tool.icon} size={18} color="#9fcbed" /></span>
        <span className="grow"><b>{tool.title}</b><span className="small mute">{tool.detail}</span></span>
        <Icon name="chev" size={16} color="#5d7096" />
      </button>)}
    </nav>
    {state.error && !health && <p className="error" role="alert">{state.error}</p>}
    <MountLevel calibration={health?.calibration ?? null} />
    <Thermals state={state} />
    <Processor health={health} />
    <Storage health={health} snapshot={snapshot} />
  </div>
}
