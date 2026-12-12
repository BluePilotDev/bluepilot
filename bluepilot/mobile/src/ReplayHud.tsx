/** The onroad screen's readouts over log replay: set speed and the speed limit at top left, the steering wheel at
 * top right and the driver-monitoring face at bottom left, from the clip's recorded HUD track (routeScene.ts). */
import type { HudFrame } from './routeScene'

const KPH_TO_MPH = 0.621371

function SetSpeed({ kph, metric, engaged }: { kph: number | null; metric: boolean; engaged: boolean }) {
  const value = kph === null ? '–' : Math.round(metric ? kph : kph * KPH_TO_MPH)
  return <div className={engaged && kph !== null ? 'hud-max hud-max-on' : 'hud-max'} aria-label={`Set speed ${value}`}>
    <small>MAX</small><b>{value}</b>
  </div>
}

function SpeedLimit({ mps, metric }: { mps: number; metric: boolean }) {
  const value = Math.round(mps * (metric ? 3.6 : 2.23694))
  // The sign the driver sees: a US regulatory sign in miles, a red ring in kilometres
  return metric
    ? <div className="hud-limit hud-limit-ring" aria-label={`Speed limit ${value} km/h`}><b>{value}</b></div>
    : <div className="hud-limit hud-limit-us" aria-label={`Speed limit ${value} mph`}><small>SPEED<br />LIMIT</small><b>{value}</b></div>
}

function SteeringWheel({ degrees, engaged }: { degrees: number; engaged: boolean }) {
  // openpilot's angle is positive to the left; the wheel turns the same way the driver's hands do
  return <div className={engaged ? 'hud-wheel hud-wheel-on' : 'hud-wheel'} aria-label={`Steering ${Math.round(degrees)} degrees`}>
    <svg viewBox="-50 -50 100 100" style={{ transform: `rotate(${-degrees}deg)` }} aria-hidden="true">
      <circle r="40" fill="none" strokeWidth="9" />
      <circle r="9" />
      <path d="M -38 -4 L -9 -2 M 38 -4 L 9 -2 M 0 9 L 0 38" fill="none" strokeWidth="9" strokeLinecap="round" />
    </svg>
  </div>
}

function DriverMonitor({ driver }: { driver: NonNullable<HudFrame['driver']> }) {
  const tone = !driver.watching ? 'idle' : !driver.face ? 'lost' : driver.distracted ? 'warn' : 'ok'
  // The face turns with the recorded head pose, as on the onroad screen
  const x = Math.max(-1, Math.min(1, driver.yaw / 30)) * 9
  const y = Math.max(-1, Math.min(1, -driver.pitch / 30)) * 9
  const label = !driver.watching ? 'Driver monitoring by wheel touch' : !driver.face ? 'No face detected' :
    driver.distracted ? 'Driver distracted' : 'Driver attentive'
  const awareness = Math.max(0, Math.min(100, driver.awareness))
  return <div className={`hud-dm hud-dm-${tone}`} role="img" aria-label={`${label}, awareness ${awareness}%`}>
    <svg viewBox="-50 -50 100 100" aria-hidden="true">
      <circle className="hud-dm-track" r="44" fill="none" strokeWidth="6" />
      <circle className="hud-dm-level" r="44" fill="none" strokeWidth="6" pathLength="100"
              strokeDasharray={`${awareness} 100`} transform="rotate(-90)" />
      <g transform={`translate(${x} ${y})`}>
        <ellipse rx="17" ry="21" fill="none" strokeWidth="5" />
        <circle cx="-6" cy="-4" r="2.6" /><circle cx="6" cy="-4" r="2.6" />
        <path d="M -6 8 Q 0 12 6 8" fill="none" strokeWidth="3.5" strokeLinecap="round" />
      </g>
    </svg>
  </div>
}

export function ReplayHud({ hud, metric, engaged }: { hud: HudFrame | null; metric: boolean; engaged: boolean }) {
  if (!hud) return null
  return <>
    <div className="hud-top-left">
      <SetSpeed kph={hud.setKph} metric={metric} engaged={engaged} />
      {hud.limitMps !== null && <SpeedLimit mps={hud.limitMps} metric={metric} />}
    </div>
    <SteeringWheel degrees={hud.steeringDeg} engaged={engaged} />
    {hud.driver && <DriverMonitor driver={hud.driver} />}
  </>
}
