import { memo, useEffect, useMemo, useRef } from 'react'
import type { CSSProperties } from 'react'
import type { Point } from './companionApi'
import { clock, currentSample, prepareTelemetry, telemetryGaps } from './routeTelemetry'

type Series = ReturnType<typeof prepareTelemetry>
type Palette = Record<'text' | 'grid' | 'muted' | 'track' | 'accent' | 'periwinkle' | 'mint' | 'gold', string>
type Draw = (context: CanvasRenderingContext2D, width: number, height: number, colors: Palette) => void

/** Chart colors come from the theme's custom properties so a retuned theme redraws without code changes. */
function palette(element: Element): Palette {
  const style = getComputedStyle(element)
  const read = (name: string, fallback: string) => style.getPropertyValue(name).trim() || fallback
  const text = read('--subtle', style.color)
  return {
    text, muted: text, grid: read('--border', text), track: read('--surface-sunken', read('--surface-raised', read('--border', text))),
    accent: read('--accent', text), periwinkle: read('--periwinkle', read('--accent', text)),
    mint: read('--mint', read('--accent', text)), gold: read('--gold', read('--accent', text)),
  }
}

function Plot({ label, draw }: { label: string; draw: Draw }) {
  const ref = useRef<HTMLCanvasElement>(null)
  useEffect(() => {
    const canvas = ref.current
    if (!canvas) return
    const target = canvas
    function redraw() {
      const bounds = target.getBoundingClientRect()
      if (!bounds.width || !bounds.height) return
      const ratio = Math.min(2, window.devicePixelRatio || 1)
      target.width = Math.ceil(bounds.width * ratio)
      target.height = Math.ceil(bounds.height * ratio)
      const context = target.getContext('2d')
      if (!context) return
      context.scale(ratio, ratio)
      draw(context, bounds.width, bounds.height, palette(target))
    }
    const observer = new ResizeObserver(redraw)
    observer.observe(target)
    const theme = new MutationObserver(redraw)
    theme.observe(document.documentElement, { attributes: true, attributeFilter: ['class', 'style', 'data-theme'] })
    const scheme = window.matchMedia('(prefers-color-scheme: dark)')
    scheme.addEventListener('change', redraw)
    redraw()
    return () => {
      observer.disconnect()
      theme.disconnect()
      scheme.removeEventListener('change', redraw)
    }
  }, [draw])
  return <canvas ref={ref} role="img" aria-label={label} />
}

const SpeedPlot = memo(function SpeedPlot({ data, duration, multiplier, unit }: {
  data: Series; duration: number; multiplier: number; unit: string
}) {
  const top = Math.max(10, Math.ceil((data.peak ?? 0) * multiplier / 10) * 10)
  const draw = useMemo<Draw>(() => (ctx, width, height, colors) => {
    const bottom = height - 21
    const plotTop = 12
    const x = (time: number) => time * width / duration
    const y = (speed: number) => bottom - speed * multiplier / top * (bottom - plotTop)
    const axisLabel = Math.max(10, Math.min(13, width / 45))
    ctx.font = `${axisLabel}px system-ui`
    ctx.fillStyle = colors.text
    ctx.strokeStyle = colors.grid
    ctx.lineWidth = 1
    for (let row = 0; row <= 3; row++) {
      const value = row * top / 3
      const gy = y(value / multiplier)
      ctx.globalAlpha = .55
      ctx.beginPath()
      ctx.moveTo(0, gy)
      ctx.lineTo(width, gy)
      ctx.stroke()
      ctx.globalAlpha = 1
      if (row) ctx.fillText(String(Math.round(value)), 10, gy + axisLabel + 1)
    }

    ctx.fillStyle = colors.track
    ctx.globalAlpha = .5
    for (const gap of telemetryGaps(data.speedIntervals, duration)) {
      ctx.fillRect(x(gap.start), 0, x(gap.end - gap.start), bottom)
    }

    ctx.fillStyle = colors.accent
    ctx.globalAlpha = .18
    ctx.beginPath()
    for (const row of data.speedIntervals) {
      const left = x(row.start)
      const right = x(row.end)
      ctx.moveTo(left, bottom)
      ctx.lineTo(left, y(row.value))
      ctx.lineTo(right, y(row.next))
      ctx.lineTo(right, bottom)
      ctx.closePath()
    }
    ctx.fill()
    ctx.globalAlpha = 1

    const line = ctx.createLinearGradient(0, 0, width, 0)
    line.addColorStop(0, colors.periwinkle)
    line.addColorStop(.5, colors.accent)
    line.addColorStop(1, colors.mint)
    ctx.strokeStyle = line
    ctx.lineWidth = 2.4
    ctx.lineCap = 'round'
    ctx.beginPath()
    for (const row of data.speedIntervals) {
      ctx.moveTo(x(row.start), y(row.value))
      ctx.lineTo(x(row.end), y(row.next))
    }
    ctx.stroke()
    ctx.fillStyle = line
    for (const sample of data.speed) {
      ctx.beginPath()
      ctx.arc(x(sample.time), y(sample.value), 1.15, 0, Math.PI * 2)
      ctx.fill()
    }

    ctx.fillStyle = colors.track
    ctx.fillRect(0, bottom + 9, width, 5)
    for (const row of data.engagementIntervals) {
      ctx.fillStyle = row.value ? colors.mint : colors.muted
      ctx.globalAlpha = row.value ? 1 : .6
      ctx.fillRect(x(row.start), bottom + 9, x(row.end - row.start), 5)
    }
    ctx.globalAlpha = 1
  }, [data, duration, multiplier, top])
  return <Plot label={`Speed in ${unit}, with engagement below the chart and breaks where there are no samples`} draw={draw} />
})

function projectTrace(position: Series['position']) {
  const origin = position[0]?.value
  if (!origin) return []
  const eastScale = Math.cos(origin[0] * Math.PI / 180)
  const projected = position.map(({ time, value }) => ({
    time, x: (((value[1] - origin[1] + 540) % 360) - 180) * eastScale, y: origin[0] - value[0],
  }))
  const lowX = Math.min(...projected.map(point => point.x))
  const lowY = Math.min(...projected.map(point => point.y))
  const spanX = Math.max(1e-6, Math.max(...projected.map(point => point.x)) - lowX)
  const spanY = Math.max(1e-6, Math.max(...projected.map(point => point.y)) - lowY)
  const scale = .8 / Math.max(spanX, spanY)
  return projected.map(point => ({
    time: point.time,
    value: [(.5 - spanX * scale / 2) + (point.x - lowX) * scale, (.5 - spanY * scale / 2) + (point.y - lowY) * scale] as const,
  }))
}

const TracePlot = memo(function TracePlot({ path }: { path: ReturnType<typeof projectTrace> }) {
  const draw = useMemo<Draw>(() => (ctx, width, height, colors) => {
    ctx.strokeStyle = colors.grid
    ctx.globalAlpha = .5
    ctx.lineWidth = 1
    ctx.beginPath()
    for (let x = .5; x < width; x += 24) { ctx.moveTo(x, 0); ctx.lineTo(x, height) }
    for (let y = .5; y < height; y += 24) { ctx.moveTo(0, y); ctx.lineTo(width, y) }
    ctx.stroke()
    ctx.globalAlpha = 1
    ctx.strokeStyle = colors.accent
    ctx.lineWidth = 3
    ctx.lineJoin = 'round'
    ctx.beginPath()
    let previous = -10
    for (const point of path) {
      const x = point.value[0] * width
      const y = point.value[1] * height
      if (point.time - previous > 2.5) ctx.moveTo(x, y)
      else ctx.lineTo(x, y)
      previous = point.time
    }
    ctx.stroke()
    for (const [index, color] of [[0, colors.mint], [path.length - 1, colors.gold]] as const) {
      const point = path[index]
      if (!point) continue
      ctx.fillStyle = color
      ctx.beginPath()
      ctx.arc(point.value[0] * width, point.value[1] * height, 4, 0, Math.PI * 2)
      ctx.fill()
    }
  }, [path])
  return <Plot label="Recorded GPS trace showing start and end points" draw={draw} />
})

export function ClipCharts({ points, time, duration, metric, view = 'both' }: {
  points: Point[]; time: number; duration: number; metric: boolean; view?: 'both' | 'speed' | 'map'
}) {
  const data = useMemo(() => prepareTelemetry(points, duration), [points, duration])
  const path = useMemo(() => projectTrace(data.position), [data.position])
  const sample = currentSample(data.speed, time)
  const engagement = currentSample(data.engagement, time)
  const location = currentSample(path, time)
  const multiplier = metric ? 3.6 : 2.23694
  const unit = metric ? 'km/h' : 'mph'
  const displayed = (speed: number | undefined) => speed === undefined ? '—' : String(Math.round(speed * multiplier))
  const progress = duration ? Math.max(0, Math.min(100, time / duration * 100)) : 0

  return <>
    {view !== 'map' && duration > 0 && (data.speed.length || data.engagement.length) > 0 && <section className="telemetry-panel" aria-label="Clip telemetry">
      <div className="chart-heading">
        <div><h3>Speed &amp; engagement</h3><p>{engagement ? engagement.value ? 'Engaged' : 'Disengaged' : 'No engagement sample'} at {clock(time)}</p></div>
        <div className="cursor-value"><strong>{displayed(sample?.value)}</strong><span>{unit}</span></div>
      </div>
      <div className="chart-plot speed-plot">
        <SpeedPlot data={data} duration={duration} multiplier={multiplier} unit={unit} />
        <span className="plot-cursor" aria-hidden="true" style={{ '--cursor': `${progress}%` } as CSSProperties} />
      </div>
      <div className="chart-legend"><span className="legend-dot engaged">Engaged</span><span className="legend-dot disengaged">Disengaged</span>
        <span className="legend-dot missing">No samples</span></div>
      <dl className="clip-metrics">
        <div><dt>Avg. speed</dt><dd>{displayed(data.average)} {data.average !== undefined && <small>{unit}</small>}</dd></div>
        <div><dt>Peak speed</dt><dd>{displayed(data.peak)} {data.peak !== undefined && <small>{unit}</small>}</dd></div>
        <div><dt>Engaged time</dt><dd>{data.observed > 0 ? clock(data.engaged) : '—'}</dd></div>
      </dl>
      {data.observed > 0 && <p className="coverage-note">{clock(data.observed)} of {clock(duration)} has engagement samples.</p>}
    </section>}
    {view !== 'speed' && path.length > 1 && <section className="telemetry-panel" aria-label="GPS trace">
      <div className="chart-heading"><div><h3>GPS trace</h3><p>{path.length} recorded fixes · {location ? `At ${clock(location.time)}` : 'No fix at playhead'}</p></div></div>
      <div className="chart-plot trace-plot">
        <TracePlot path={path} />
        {location && <span className="map-cursor" aria-hidden="true" style={{ left: `${location.value[0] * 100}%`,
          top: `${location.value[1] * 100}%` }} />}
      </div>
      <div className="chart-legend"><span className="legend-dot engaged">Start</span><span className="legend-dot end">End</span>
        <span className="legend-dot cursor">Playhead</span></div>
    </section>}
  </>
}

/** The small map in the corner of the playback stage: this clip's GPS path and a dot at the playhead. Drawn from the
 *  recorded fixes alone, so it needs no map tiles. */
export const StageMap = memo(function StageMap({ points, duration, time }: { points: Point[]; duration: number; time: number }) {
  const data = useMemo(() => prepareTelemetry(points, duration), [points, duration])
  const path = useMemo(() => projectTrace(data.position), [data.position])
  const line = useMemo(() => {
    let previous = -10
    return path.map(point => {
      const command = point.time - previous > 2.5 ? 'M' : 'L'
      previous = point.time
      return `${command}${(point.value[0] * 100).toFixed(1)} ${(point.value[1] * 100).toFixed(1)}`
    }).join('')
  }, [path])
  if (path.length < 2) return null
  const here = currentSample(path, time)
  return <span className="rd-stage-trace" aria-hidden="true">
    <svg viewBox="0 0 100 100" preserveAspectRatio="xMidYMid meet">
      <path d={line} />
      {here && <circle cx={here.value[0] * 100} cy={here.value[1] * 100} r="5" />}
    </svg>
  </span>
})
