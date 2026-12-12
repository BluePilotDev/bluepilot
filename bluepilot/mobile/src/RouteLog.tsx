import { memo, useMemo, useState } from 'react'
import type { CSSProperties } from 'react'
import type { ClipTelemetry } from './companionApi'
import { activityLanes, clock, currentSample, sampleAt } from './routeTelemetry'

type ActivityLane = ReturnType<typeof activityLanes>[number]

const ActivityBands = memo(function ActivityBands({ lane, duration }: { lane: ActivityLane; duration: number }) {
  return <div className={`activity-bands activity-${lane.color}`} aria-hidden="true">
    {lane.intervals.filter(interval => interval.active !== false && interval.end > interval.start).map(interval =>
      <span key={interval.start} className={interval.active ? 'active' : 'gap'}
            style={{ left: `${interval.start / duration * 100}%`, width: `${(interval.end - interval.start) / duration * 100}%` }} />)}
    <i />
  </div>
})

function ActivityTimeline({ telemetry, time, onSeek }: {
  telemetry: ClipTelemetry; time: number; onSeek: (time: number) => void
}) {
  const [signal, setSignal] = useState('')
  const { activity, duration } = telemetry
  const lanes = useMemo(() => activityLanes(activity, duration), [activity, duration])
  const selected = lanes.find(lane => lane.label === signal)
  const transitions = useMemo(() => [...new Set((selected ? [selected] : lanes).flatMap(lane => lane.transitions
    .filter(change => change.time > 0).map(change => change.time)))].sort((a, b) => a - b), [lanes, selected])
  if (!lanes.length) return null
  const previous = transitions.filter(at => at < time - .001).at(-1)
  const next = transitions.find(at => at > time + .001)
  const position = Math.max(0, Math.min(time / duration, 1)) * 100
  const milliseconds = Math.round(time * 1000)

  return <div className="activity-timeline" role="group" aria-label="Driver and assist activity">
    <div className="section-heading"><h3>Driver and assist activity</h3>
      <time className="status-label">{clock(milliseconds / 1000)}.{String(milliseconds % 1000).padStart(3, '0')}</time>
    </div>
    <div className="activity-rows" style={{ '--activity-playhead': `${position}%` } as CSSProperties}>
      {lanes.map(lane => {
        const state = sampleAt(lane.transitions, time)?.active
        const reading = state == null ? 'No sample' : state ? 'Active' : 'Off'
        return <div className="activity-row" key={lane.label}>
          <span>{lane.label}</span><ActivityBands lane={lane} duration={duration} />
          <output aria-label={`${lane.label} at playhead`} aria-live="off">{reading}</output>
        </div>
      })}
    </div>
    {lanes.some(lane => lane.intervals.some(interval => interval.active === null)) &&
      <small className="timeline-gap-label">Striped sections have no samples</small>}
    <div className="activity-controls">
      <label className="field">Jump by signal
        <select value={selected?.label ?? ''} onChange={event => setSignal(event.target.value)}>
          <option value="">All signals</option>
          {lanes.map(lane => <option key={lane.label}>{lane.label}</option>)}
        </select>
      </label>
      <div className="button-row">
        <button className="secondary compact" type="button" disabled={previous === undefined}
                onClick={() => previous !== undefined && onSeek(previous)}>Previous change</button>
        <button className="secondary compact" type="button" disabled={next === undefined}
                onClick={() => next !== undefined && onSeek(next)}>Next change</button>
      </div>
    </div>
  </div>
}

export function RouteLog({ telemetry, time, metric, onSeek }: {
  telemetry: ClipTelemetry; time: number; metric: boolean; onSeek: (time: number) => void
}) {
  const series = useMemo(() => telemetry.points.map(point => ({ time: point.time, value: point })), [telemetry.points])
  const current = currentSample(series, time)
  const point = current?.value
  const speed = point?.speedMps
  const reading = (value?: boolean) => value === undefined ? undefined : value ? 'Yes' : 'No'
  const fields = [
    ['Vehicle speed', speed === undefined ? undefined : `${(speed * (metric ? 3.6 : 2.23694)).toFixed(1)} ${metric ? 'km/h' : 'mph'}`],
    ['Driving assist active', telemetry.activity?.assist?.length ? undefined : reading(point?.engaged)],
    ['Steering angle', point?.steeringDeg === undefined ? undefined : `${point.steeringDeg.toFixed(1)}°`],
    ['Brake pressed', telemetry.activity?.driver?.length ? undefined : reading(point?.brakePressed)],
    ['Accelerator pressed', telemetry.activity?.driver?.length ? undefined : reading(point?.gasPressed)],
  ]
  const previous = series.filter(item => item.time < time - .05).at(-1)
  const next = series.find(item => item.time > time + .05)
  const available = fields.filter(([, value]) => value !== undefined)
  return <>
    <ActivityTimeline telemetry={telemetry} time={time} onSeek={onSeek} />
    <div className="section-heading">
      <h3>Log signals</h3>
      {current && <span className="status-label">Sample at {clock(current.time)}</span>}
    </div>
    {available.length > 0 ? <dl className="metadata-grid log-signals">
      {available.map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
    </dl> : <p>No vehicle signals at this point.</p>}
    {series.length > 0 && <div className="button-row">
      <button className="secondary compact" type="button" disabled={!previous}
              onClick={() => previous && onSeek(previous.time)}>Previous sample</button>
      <button className="secondary compact" type="button" disabled={!next}
              onClick={() => next && onSeek(next.time)}>Next sample</button>
    </div>}
  </>
}
