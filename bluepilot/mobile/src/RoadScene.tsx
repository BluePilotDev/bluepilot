import { useEffect, useRef, useState } from 'react'
import { Segments } from './ScreenUI'
import type { LiveConnection } from './bluetooth'
import { LIVE_DISTANCE_GRID } from './liveTelemetry'
import type { LiveReading, RoadLine } from './liveTelemetry'
import { useLiveReading } from './useLiveReading'
import { LiveCamera } from './LiveCamera'

const CAMERA_STILL = new URL('./assets/demo-road.jpg', import.meta.url).href

export function DemoCamera() {
  return <div className="road-stage camera-stage">
    <img src={CAMERA_STILL} alt="Synthetic road-camera preview from a fictional highway" />
    <span className="stage-label">Sample camera still</span>
  </div>
}

export function RoadScene({ seconds, engaged }: { seconds: number; engaged: boolean }) {
  const ref = useRef<HTMLCanvasElement>(null)

  useEffect(() => {
    const context = ref.current?.getContext('2d')
    if (!context) return
    const { width, height } = context.canvas
    const horizon = height * .36
    const vanishingX = width * .5 + Math.sin(seconds / 10) * width * .08
    const depth = height - horizon
    const sky = context.createLinearGradient(0, 0, 0, height)
    sky.addColorStop(0, '#0b1520')
    sky.addColorStop(.35, '#25374e')
    sky.addColorStop(.5, '#182634')
    sky.addColorStop(1, '#0a121c')
    context.fillStyle = sky
    context.fillRect(0, 0, width, height)

    const point = (side: number, t: number): [number, number] => {
      const forward = Math.pow(t, 1.8)
      return [vanishingX + (width * .5 - vanishingX) * t + side * width * .28 * forward, horizon + depth * forward]
    }

    const ribbon = (left: number, right: number, fill: CanvasGradient | string) => {
      context.beginPath()
      for (let step = 0; step <= 20; step++) context.lineTo(...point(left, step / 20))
      for (let step = 20; step >= 0; step--) context.lineTo(...point(right, step / 20))
      context.closePath()
      context.fillStyle = fill
      context.fill()
    }

    const asphalt = context.createLinearGradient(0, horizon, 0, height)
    asphalt.addColorStop(0, '#243649')
    asphalt.addColorStop(1, '#161f2a')
    ribbon(-2.55, 2.55, asphalt)

    context.strokeStyle = '#5e7386'
    for (const side of [-2.55, 2.55]) {
      context.beginPath()
      for (let step = 0; step <= 20; step++) context.lineTo(...point(side, step / 20))
      context.lineWidth = 1.5
      context.stroke()
    }

    for (const side of [-.8, .8]) {
      for (let offset = -.24 + (seconds / 4) % .24; offset < 1; offset += .24) {
        const start = Math.max(0, offset)
        const end = Math.min(1, offset + .098)
        if (end <= start) continue
        context.beginPath()
        context.moveTo(...point(side, start))
        context.lineTo(...point(side, end))
        context.strokeStyle = '#8ca0b0'
        context.lineWidth = Math.max(1, start * 4)
        context.stroke()
      }
    }

    const planned = context.createLinearGradient(0, horizon, 0, height)
    planned.addColorStop(0, engaged ? '#5da8ff12' : '#9eb4ce08')
    planned.addColorStop(.65, engaged ? '#5da8ff64' : '#9eb4ce28')
    planned.addColorStop(1, engaged ? '#5da8ffba' : '#9eb4ce58')
    ribbon(-.23, .23, planned)

    const [leadX, leadY] = point(.03, .46 + Math.sin(seconds / 7) * .035)
    context.fillStyle = '#b7c6d7'
    context.fillRect(leadX - 18, leadY - 19, 36, 23)
    context.fillStyle = '#2c4259'
    context.fillRect(leadX - 13, leadY - 15, 26, 7)
    context.fillStyle = '#ff7e82'
    context.fillRect(leadX - 14, leadY - 3, 6, 2)
    context.fillRect(leadX + 8, leadY - 3, 6, 2)
  }, [seconds, engaged])

  return <div className="road-stage">
    <canvas ref={ref} width={840} height={440} role="img" aria-label="Rendered demo lanes, predicted path, and lead vehicle" />
    <span className="stage-label">Sample road model</span>
  </div>
}

type RoadLines = { path: RoadLine; left: RoadLine | null; right: RoadLine | null }
type RoadLead = { distanceM: number; offsetM: number | null }

function LiveRoad({ reading }: { reading: LiveReading }) {
  return <div className="road-stage live-road">
    <RoadCanvas road={reading.road ?? null} lead={reading.lead ?? null} active={reading.assist === 'Active'}
                label="Vehicle-relative view of the live model path and lead vehicle" />
    <span className="stage-label">Live road model</span>
  </div>
}

/** The comma's model path, lane lines and lead, drawn from the car's seat. Live view and log playback share it. */
export function RoadCanvas({ road, lead, active, label }: { road: RoadLines | null; lead: RoadLead | null; active: boolean; label: string }) {
  const canvas = useRef<HTMLCanvasElement>(null)
  useEffect(() => {
    const context = canvas.current?.getContext('2d')
    if (!context) return
    const { width, height } = context.canvas
    const horizon = height * .17
    const background = context.createLinearGradient(0, 0, 0, height)
    background.addColorStop(0, '#142842')
    background.addColorStop(.36, '#152232')
    background.addColorStop(1, '#0a141f')
    context.fillStyle = background
    context.fillRect(0, 0, width, height)

    const project = (forward: number, lateral: number): [number, number] => [
      width / 2 + lateral * width * .16 / (1 + forward / 12),
      horizon + (height - horizon) / (1 + forward / 16),
    ]
    function paintBand(left: RoadLine, right: RoadLine, color: CanvasGradient) {
      if (!context) return
      context.fillStyle = color
      context.beginPath()
      for (let i = 1; i < left.length; i++) {
        const [a, b, c, d] = [left[i - 1], left[i], right[i], right[i - 1]]
        if (a === null || b === null || c === null || d === null || d <= a || c <= b) continue
        context.moveTo(...project(LIVE_DISTANCE_GRID[i - 1], a))
        context.lineTo(...project(LIVE_DISTANCE_GRID[i], b))
        context.lineTo(...project(LIVE_DISTANCE_GRID[i], c))
        context.lineTo(...project(LIVE_DISTANCE_GRID[i - 1], d))
        context.closePath()
      }
      context.fill()
    }
    function trace(line: RoadLine | null) {
      if (!line || !context) return
      context.lineCap = 'round'
      for (let index = 1; index < line.length; index++) {
        const a = line[index - 1], b = line[index]
        if (a === null || b === null) continue
        context.beginPath()
        context.moveTo(...project(LIVE_DISTANCE_GRID[index - 1], a))
        context.lineTo(...project(LIVE_DISTANCE_GRID[index], b))
        context.lineWidth = 6 / (1 + LIVE_DISTANCE_GRID[index - 1] / 12)
        context.strokeStyle = '#a8c4e1'
        context.stroke()
      }
    }

    if (road) {
      const { left, right, path } = road
      if (left && right) {
        const surface = context.createLinearGradient(0, horizon, 0, height)
        surface.addColorStop(0, '#b4ccf408')
        surface.addColorStop(1, '#b4ccf42c')
        paintBand(left, right, surface)
      }
      const corridor = context.createLinearGradient(0, horizon, 0, height)
      corridor.addColorStop(.12, '#8cbbef18')
      corridor.addColorStop(.85, active ? '#50c8eee6' : '#768eb1c9')
      paintBand(path.map(y => y === null ? null : y - .55), path.map(y => y === null ? null : y + .55), corridor)
      trace(left)
      trace(right)
    }
    if (lead && lead.offsetM !== null && lead.distanceM <= LIVE_DISTANCE_GRID.at(-1)!) {
      const [x, y] = project(lead.distanceM, lead.offsetM)
      const marker = 7 + 20 / (1 + lead.distanceM / 18)
      context.fillStyle = '#ffc991'
      context.beginPath()
      context.moveTo(x, y)
      context.lineTo(x - marker, y - marker)
      context.lineTo(x + marker, y - marker)
      context.closePath()
      context.fill()
    }
  }, [road, lead, active])
  return <canvas ref={canvas} width={840} height={490} role="img" aria-label={label} />
}

export function LiveView({ demo, connection, parked, remembered, livePreview, cameraPreview }: {
  demo: boolean; connection: LiveConnection | null; parked: boolean; remembered: boolean
  livePreview?: boolean; cameraPreview?: boolean
}) {
  const [source, setSource] = useState<'road' | 'camera'>('road')
  const [running, setRunning] = useState(true)
  const [time, setTime] = useState(0)
  const reading = useLiveReading(demo ? null : connection)

  useEffect(() => {
    if (!demo || !running || source !== 'road') return
    const timer = setInterval(() => setTime(value => value + .1), 100)
    return () => clearInterval(timer)
  }, [demo, running, source])

  const metric = reading?.metric === true
  const velocity = reading?.vehicle?.speedMps
  const cruise = reading?.vehicle?.setKph
  const speed = demo ? 63 + Math.floor(Math.sin(time / 4) * 3) :
    velocity == null ? '—' : Math.round(velocity * (metric ? 3.6 : 2.23694))
  const setSpeed = demo ? 65 : cruise == null ? '—' : Math.round(cruise * (metric ? 1 : .621371))
  const lead = demo ? 37 : reading?.lead ? Math.round(reading.lead.distanceM * (metric ? 1 : 3.28084)) : '—'
  const speedUnit = metric ? 'km/h' : 'mph'
  const waiting = !connection && livePreview === false ? 'Live View preview is off on this comma.' :
    parked ? 'Live View starts when the comma goes on road.' :
    connection ? 'Waiting for fresh driving data from the comma.' :
    remembered ? 'Waiting to reconnect to your comma.' : 'Pair with your comma while parked to enable Live View.'

  return (
    <section className="live-view">
      <div className="section-heading">
        <h2>Live view</h2>
        {!demo && source === 'road' && <span className="status-label">
          {reading ? 'Live · Bluetooth' : !connection && livePreview === false ? 'Preview off' : parked ? 'Parked' : 'Waiting'}
        </span>}
      </div>
      <Segments label="Live view source" options={[['road', 'Beyond Road'], ['camera', 'Camera']]}
                value={source} onChange={setSource} />
      <div className="live-layout">
        {demo ? source === 'road' ? <RoadScene seconds={time} engaged /> : <DemoCamera /> :
        source === 'camera' ? <LiveCamera key={connection?.identity ?? 'parked'} connection={connection}
                                        preview={cameraPreview} /> :
        reading && (reading.road || reading.lead) ? <LiveRoad reading={reading} /> :
        <div className="view-waiting">
          <strong>Beyond Road</strong>
          <p>{reading ? 'Waiting for model geometry.' : waiting}</p>
        </div>}
        <div className="live-side">
          <dl className="live-metrics">
            <div><dt>Speed</dt><dd>{speed} {(demo || reading?.vehicle) && <small>{speedUnit}</small>}</dd></div>
            <div><dt>Set speed</dt><dd>{setSpeed} {(demo || reading?.vehicle) && <small>{speedUnit}</small>}</dd></div>
            <div><dt>Lead distance</dt><dd>{lead} {(demo || reading?.lead) && <small>{demo || metric ? 'm' : 'ft'}</small>}</dd></div>
            {reading?.assist && <div><dt>Driving assist</dt><dd className="assist-reading">{reading.assist}</dd></div>}
            {reading?.battery !== undefined && <div><dt>Hybrid battery</dt><dd>{reading.battery}<small>%</small></dd></div>}
          </dl>
          {demo && source === 'road' && <button className="secondary" type="button" onClick={() => setRunning(!running)}>
            {running ? 'Pause demo' : 'Resume demo'}
          </button>}
        </div>
      </div>
    </section>
  )
}
