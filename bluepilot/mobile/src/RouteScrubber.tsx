import { useMemo, useRef, useState } from 'react'
import type { CSSProperties, PointerEvent } from 'react'
import type { RouteEvent } from './companionApi'
import { clock } from './routeTelemetry'
import { clusterEvents } from './routeTimeline'

export const EVENT_LABELS = { alert: 'Alert', disengagement: 'Disengagement', tag: 'Tag', laneChange: 'Lane change', stop: 'Stop' }

export function eventLabel(name: string) {
  const phrase = name.replace(/([a-z0-9])([A-Z])/g, '$1 $2').toLowerCase()
  return phrase.charAt(0).toUpperCase() + phrase.slice(1)
}

export type TimelineFrame = { image?: string | null; span?: number }


type ScrubberProps = {
  time: number; duration: number; events: RouteEvent[]; onSeek: (time: number) => void
  drive?: { gaps: { start: number; end: number }[]; estimated: boolean }
  frames?: TimelineFrame[]
  /** Spans where openpilot was engaged, drawn as a band along the bottom of the track. */
  engaged?: { start: number; end: number }[]
}

export function TimeScrubber({ time, duration, events, onSeek, drive, frames, engaged }: ScrubberProps) {
  const pointer = useRef<{ id: number; x: number; dragged: boolean } | null>(null)
  const keyboard = useRef<HTMLInputElement>(null)
  const [preview, setPreview] = useState<number | null>(null)
  const [selected, setSelected] = useState<RouteEvent | null>(null)
  const markers = useMemo(() => events.filter(event =>
    Number.isFinite(event.time) && event.time >= 0 && event.time <= duration), [events, duration])

  const pins = useMemo(() => clusterEvents(markers, duration * .06), [markers, duration])

  if (!Number.isFinite(duration) || duration <= 0) return null
  const shown = Math.max(0, Math.min(preview ?? time, duration))
  const percent = (value: number) => `${value / duration * 100}%`

  function timeAt(event: PointerEvent<HTMLDivElement>) {
    const { left, width } = event.currentTarget.getBoundingClientRect()
    return width > 0 ? Math.max(0, Math.min((event.clientX - left) / width, 1)) * duration : shown
  }

  function finish(event: PointerEvent<HTMLDivElement>) {
    const start = pointer.current
    if (!start || start.id !== event.pointerId) return
    const target = timeAt(event)
    let marker: RouteEvent | null = null
    if (!start.dragged && Math.abs(event.clientX - start.x) < 5) {
      let distance = 8 * duration / event.currentTarget.getBoundingClientRect().width
      for (const candidate of markers) {
        const delta = Math.abs(candidate.time - target)
        if (delta >= distance) continue
        distance = delta
        marker = candidate
      }
    }
    pointer.current = null
    setPreview(null)
    setSelected(marker)
    onSeek(marker?.time ?? target)
  }

  function cancel(event: PointerEvent<HTMLDivElement>) {
    if (pointer.current?.id !== event.pointerId) return
    pointer.current = null
    setPreview(null)
  }

  const label = drive ? 'Drive timeline' : 'Recorded timeline'
  const selectedLabel = selected && Math.abs(shown - selected.time) < .1 ? eventLabel(selected.name) : null
  return <div className="playhead">
    <div className="timeline-heading">
      <strong title={selectedLabel ?? undefined}>{selectedLabel ?? label}</strong>
      {drive?.estimated && <span className="timeline-estimated">Estimated timing</span>}
      <div className="timeline-times">
        <output aria-label="Current time">{clock(shown)}</output><span aria-hidden="true">/</span><span>{clock(duration)}</span>
      </div>
    </div>
    {pins.length > 0 && <div className="timeline-pins">
      {pins.map(pin => <button key={pin.time} type="button" className={`timeline-pin ${pin.kind}`}
        style={{ '--marker-position': percent(pin.time) } as CSSProperties}
        aria-label={`${pin.events.length === 1 ? eventLabel(pin.events[0].name) : `${pin.events.length} events`} at ${clock(pin.time)}`}
        onClick={() => { setSelected(pin.events[0]); onSeek(pin.time) }}>
        <i />{pin.events.length > 1 && <b>{pin.events.length}</b>}
      </button>)}
    </div>}
    <div className={frames ? 'timeline-plot has-frames' : 'timeline-plot'} onPointerDown={event => {
      if (!event.isPrimary || event.button !== 0) return
      pointer.current = { id: event.pointerId, x: event.clientX, dragged: false }
      event.currentTarget.setPointerCapture(event.pointerId)
      if (event.pointerType === 'mouse') keyboard.current?.focus({ preventScroll: true })
      setPreview(timeAt(event))
    }} onPointerMove={event => {
      const start = pointer.current
      if (!start || start.id !== event.pointerId) return
      start.dragged ||= Math.abs(event.clientX - start.x) >= 5
      setPreview(timeAt(event))
    }} onPointerUp={finish} onPointerCancel={cancel} onLostPointerCapture={cancel}>
      {frames && <div className="timeline-filmstrip" aria-hidden="true">
        {frames.map((frame, index) => <div key={index} className="timeline-frame" style={{ flexGrow: frame.span ?? 1 }}>
          {frame.image && <img src={frame.image} alt="" draggable={false} />}
        </div>)}
      </div>}
      {drive?.gaps.map(gap => <span aria-hidden="true" className="timeline-gap" key={gap.start}
        style={{ left: percent(gap.start), width: percent(gap.end - gap.start) }} />)}
      {engaged && engaged.length > 0 && <div className="timeline-engaged" aria-hidden="true">
        {engaged.map(span => <span key={span.start} style={{ left: percent(Math.max(0, span.start)),
          width: percent(Math.min(duration, span.end) - Math.max(0, span.start)) }} />)}
      </div>}
      <div className="timeline-progress" style={{ width: percent(shown) }} aria-hidden="true" />
      <div className="timeline-markers" aria-hidden="true">
        {markers.map((event, index) => <span key={index} className={`timeline-marker ${event.kind}`}
          style={{ '--marker-position': percent(event.time) } as CSSProperties} />)}
      </div>
      <span className="timeline-needle" aria-hidden="true" style={{ '--marker-position': percent(shown) } as CSSProperties} />
      <input ref={keyboard} type="range" min={0} max={duration} step="any" value={shown}
        aria-label={label} aria-valuetext={`${clock(shown)} of ${clock(duration)}`}
        onKeyDown={event => {
          const offsets: Record<string, number> = { ArrowLeft: -1, ArrowDown: -1, ArrowRight: 1, ArrowUp: 1,
            PageDown: -10, PageUp: 10, Home: -duration, End: duration }
          const offset = offsets[event.key]
          if (typeof offset !== 'number') return
          event.preventDefault()
          onSeek(Math.max(0, Math.min(shown + offset, duration)))
        }} onChange={event => onSeek(event.currentTarget.valueAsNumber)} />
    </div>
    {(markers.length > 0 || Boolean(drive?.gaps.length) || Boolean(engaged?.length)) &&
      <div className="timeline-key" aria-label="Timeline legend">
      {!!engaged?.length && <span className="engaged">Engaged</span>}
      {(Object.keys(EVENT_LABELS) as RouteEvent['kind'][]).filter(kind => markers.some(event => event.kind === kind))
        .map(kind => <span className={kind} key={kind}>{EVENT_LABELS[kind]}</span>)}
      {!!drive?.gaps.length && <span className="gap">Unavailable</span>}
    </div>}
  </div>
}
