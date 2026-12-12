import { createContext, useContext, useEffect, useMemo, useRef, useState } from 'react'
import type { ReactNode } from 'react'
import type { ClipTelemetry, RouteEvent } from './companionApi'
import { ClipCharts } from './RouteCharts'
import { Badges } from './RouteCards'
import type { RouteBadge } from './RouteCards'
import { EVENT_LABELS, eventLabel } from './RouteScrubber'
import { RoadCanvas } from './RoadScene'
import { ReplayHud } from './ReplayHud'
import { hudAt, sceneAt } from './routeScene'
import { clock, currentSample, prepareTelemetry } from './routeTelemetry'
import { ScreenBack, Segments } from './ScreenUI'
import './styles/routes.css'

/** One drive's detail screen, the same for recordings on the comma, uploads and saved clips:
 *  header, player, timeline, tabbed analysis, then one action area. */
export function RouteDetailLayout({ header, player, timeline, tabs, actions }: {
  header: ReactNode; player: ReactNode; timeline?: ReactNode; tabs?: ReactNode; actions?: ReactNode
}) {
  // The drive's details lead; the player and timeline follow. On a wide screen they hold the left column and the
  // tabs stack on the right. Full screen lifts the player and its timeline over the whole window.
  const main = useRef<HTMLDivElement>(null)
  const [full, setFull] = useState(false)
  useEffect(() => {
    if (!full) return
    const element = main.current
    const native = Boolean(document.fullscreenEnabled && element?.requestFullscreen)
    if (native) element!.requestFullscreen().catch(() => undefined)
    document.documentElement.classList.add('rd-full-open')
    const onKey = (event: KeyboardEvent) => { if (event.key === 'Escape') setFull(false) }
    const onChange = () => { if (native && !document.fullscreenElement) setFull(false) }
    window.addEventListener('keydown', onKey)
    document.addEventListener('fullscreenchange', onChange)
    return () => {
      window.removeEventListener('keydown', onKey)
      document.removeEventListener('fullscreenchange', onChange)
      document.documentElement.classList.remove('rd-full-open')
      if (document.fullscreenElement) document.exitFullscreen().catch(() => undefined)
    }
  }, [full])
  return <div className="rd-detail">
    {header}
    <FullScreen.Provider value={{ full, toggle: () => setFull(value => !value) }}>
      <div ref={main} className={full ? 'rd-main rd-full' : 'rd-main'}>{player}{timeline}</div>
    </FullScreen.Provider>
    <div className="rd-side">{tabs}{actions}</div>
  </div>
}

const FullScreen = createContext<{ full: boolean; toggle: () => void } | null>(null)

export function RouteDetailHeader({ back, onBack, title, subtitle, stats = [], badges = [], action, children }: {
  back: string; onBack: () => void; title: string; subtitle?: string; stats?: [string, ReactNode][]
  badges?: RouteBadge[]; action?: ReactNode; children?: ReactNode
}) {
  // The bar and the drive details are separate grid items of .rd-detail, so the player can sit between them.
  return <header className="rd-header">
    <div className="rd-header-bar"><ScreenBack title={back} onBack={onBack} />{action}</div>
    <div className="rd-info">
      <h2 className="rd-title">{title}</h2>
      {subtitle && <p className="rd-subtitle">{subtitle}</p>}
      {stats.length > 0 && <dl className="rd-stats">
        {stats.map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
      </dl>}
      <Badges items={badges} />
      {children}
    </div>
  </header>
}

/** The picture area. Children fill a fixed 16:9 frame so switching sources never shifts the page. */
export function RouteStage({ label, children, controls, map }: {
  label?: string; children: ReactNode; controls?: ReactNode; map?: ReactNode
}) {
  const screen = useContext(FullScreen)
  // Tapping the map thumbnail makes the map the picture and shrinks the video into the corner; tapping either
  // swaps back. Only CSS moves, so a playing video keeps playing.
  const [swapped, setSwapped] = useState(false)
  const showSwap = swapped && Boolean(map)
  return <section className="rd-panel rd-player" aria-label="Playback">
    {controls && <div className="rd-player-controls">{controls}</div>}
    <div className={showSwap ? 'rd-stage rd-swapped' : 'rd-stage'}>
      <div className="rd-stage-content" onClickCapture={showSwap ? event => {
        event.stopPropagation()
        event.preventDefault()
        setSwapped(false)
      } : undefined}>
        {children}
      </div>
      {map && <button type="button" className="rd-stage-map" onClick={() => setSwapped(value => !value)}
                      aria-label={showSwap ? 'Show the video' : 'Show the map'}>{map}</button>}
      {label && !showSwap && <span className="rd-stage-label">{label}</span>}
      {screen && <button type="button" className="rd-stage-full" onClick={screen.toggle}
                         aria-label={screen.full ? 'Exit full screen' : 'Full screen'}>
        <svg viewBox="0 0 24 24" aria-hidden="true">
          <path d={screen.full ? 'M9 4v5H4M15 4v5h5M9 20v-5H4M15 20v-5h5' : 'M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5'} />
        </svg>
      </button>}
    </div>
  </section>
}

export function StageMessage({ title, children, tone }: { title: string; children?: ReactNode; tone?: 'error' }) {
  return <div className={tone === 'error' ? 'rd-stage-message rd-stage-error' : 'rd-stage-message'}
              role={tone === 'error' ? 'alert' : 'status'}>
    <strong>{title}</strong>{children}
  </div>
}

/** Logs without video: the recorded speed and assist state at the playhead. */
export function LogStage({ telemetry, time, metric }: { telemetry: ClipTelemetry | null; time: number; metric: boolean }) {
  const prepared = useMemo(() => telemetry ? prepareTelemetry(telemetry.points, telemetry.duration) : null, [telemetry])
  const speed = prepared ? currentSample(prepared.speed, time)?.value : undefined
  const engaged = prepared ? currentSample(prepared.engagement, time)?.value : undefined
  const recent = telemetry?.events.filter(event => event.time <= time && time - event.time < 4).at(-1)
  const scene = telemetry ? sceneAt(telemetry.scene, telemetry.leads, time) : null
  const hud = telemetry ? hudAt(telemetry.hud, time) : null
  // With the recorded road, the stage reads like the onroad screen: the road fills it and the readouts sit on top.
  return <div className={scene || telemetry?.scene?.length ? 'rd-log-stage rd-log-road' : 'rd-log-stage'}>
    {telemetry?.scene?.length ? <RoadCanvas road={scene?.road ?? null} lead={scene?.lead ?? null} active={engaged === true}
      label="Recorded road model, path and lead vehicle at this moment of the drive" /> : null}
    {telemetry?.scene?.length ? <ReplayHud hud={hud} metric={metric} engaged={engaged === true} /> : null}
    <div className="rd-log-speed">
      <strong>{speed === undefined ? '—' : Math.round(speed * (metric ? 3.6 : 2.23694))}</strong>
      <span>{metric ? 'km/h' : 'mph'}</span>
    </div>
    <span className={engaged ? 'rd-assist rd-assist-on' : 'rd-assist'}>
      {engaged === undefined ? 'No assist sample' : engaged ? 'Assist active' : 'Assist off'}
    </span>
    {recent && <span className={`rd-log-event rd-event-${recent.kind}`}>{eventLabel(recent.name)}</span>}
  </div>
}

export function TimelinePanel({ children }: { children: ReactNode }) {
  return <section className="rd-panel rd-timeline" aria-label="Timeline">{children}</section>
}

export function DetailTabs<T extends string>({ label, options, value, onChange, children }: {
  label: string; options: readonly (readonly [T, string])[]; value: T; onChange: (value: T) => void; children: ReactNode
}) {
  return <section className="rd-panel rd-tabs" aria-label={label}>
    {options.length > 1 && <Segments label={label} options={options} value={value} onChange={onChange} />}
    <div className="rd-tab-body">{children}</div>
  </section>
}

/** Speed, engagement and GPS for the loaded clip, with an explanation when there is nothing to draw. */
export function TelemetryOverview({ telemetry, time, duration, metric, scope, empty }: {
  telemetry: ClipTelemetry | null; time: number; duration: number; metric: boolean; scope?: string; empty?: string
}) {
  if (!telemetry || duration <= 0) return <p className="rd-empty">{empty ?? 'No timed samples were recorded for this clip.'}</p>
  const hasMetrics = telemetry.points.some(point => point.speedMps !== undefined || point.engaged !== undefined)
  const hasGps = telemetry.points.filter(point => point.position).length > 1
  return <div className="rd-overview">
    {scope && <p className="rd-scope">{scope}</p>}
    {hasMetrics ? <ClipCharts view="speed" points={telemetry.points} time={time} duration={duration} metric={metric} /> :
      <p className="rd-empty">No speed or engagement samples were recorded.</p>}
    {hasGps ? <ClipCharts view="map" points={telemetry.points} time={time} duration={duration} metric={metric} /> :
      <p className="rd-empty">No GPS trace is available for this clip.</p>}
  </div>
}

export type ListedEvent = RouteEvent & { key?: string }
const EVENT_FILTERS = [['all', 'All'], ['alert', 'Alerts'], ['disengagement', 'Disengaged'], ['laneChange', 'Lane changes'],
  ['stop', 'Stops'], ['tag', 'Tags']] as const
type EventFilter = typeof EVENT_FILTERS[number][0]

/** Events on the drive clock. Selecting one seeks the player; the entry at the playhead is marked current. */
export function EventList({ events, time, onSeek, empty, children, pageSize = 20 }: {
  events: ListedEvent[]; time: number; onSeek: (time: number) => void; empty: string; children?: ReactNode; pageSize?: number
}) {
  const [filter, setFilter] = useState<EventFilter>('all')
  const [limit, setLimit] = useState(pageSize)
  const shown = filter === 'all' ? events : events.filter(event => event.kind === filter)
  const kinds = new Set(events.map(event => event.kind))
  return <div className="rd-events">
    <div className="rd-events-heading"><h3>Events</h3><span>{events.length}</span></div>
    {kinds.size > 1 && <Segments label="Event type" options={EVENT_FILTERS.filter(([key]) => key === 'all' || kinds.has(key))}
                                 value={filter} onChange={value => { setFilter(value); setLimit(pageSize) }} />}
    {shown.length ? <ul className="rd-event-list" aria-label="Recorded events">
      {shown.slice(0, limit).map((event, index) => <li key={event.key ?? `${event.time}:${event.kind}:${event.name}:${index}`}>
        <button type="button" className={`rd-event rd-event-${event.kind}`} aria-current={Math.abs(time - event.time) < .25}
                onClick={() => onSeek(event.time)}>
          <time>{clock(event.time)}</time>
          <span className="rd-event-name">{eventLabel(event.name)}{event.detail && <small>{event.detail}</small>}</span>
          <span className="rd-event-kind">{EVENT_LABELS[event.kind]}</span>
        </button>
      </li>)}
    </ul> : <p className="rd-empty">{events.length ? 'No events match this filter.' : empty}</p>}
    {shown.length > limit && <button className="text-button" type="button" onClick={() => setLimit(value => value + pageSize)}>
      Show more events
    </button>}
    {children}
  </div>
}

export type ActionStatus = { message: string; failed: boolean }

/** Every action for a drive in one place: saving, sharing, bookmarks and removal. */
export function RouteActions({ children, status, onDownloads, note }: {
  children: ReactNode; status?: ActionStatus | null; onDownloads?: () => void; note?: ReactNode
}) {
  return <section className="rd-panel rd-actions" aria-label="Drive actions">
    <h3>Actions</h3>
    <div className="rd-action-grid">{children}</div>
    {status && <p className={status.failed ? 'rd-action-status error' : 'rd-action-status'} role={status.failed ? 'alert' : 'status'}>
      {status.message}
      {!status.failed && onDownloads && <button className="text-button" type="button" onClick={onDownloads}>Open Downloads</button>}
    </p>}
    {note}
  </section>
}
