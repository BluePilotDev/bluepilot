import { useEffect, useState } from 'react'
import type { DeviceHealth, FirmwareInfo, VehicleInfo } from './diagnosticsProtocol'
import { MountLevel } from './DeviceOverview'
import { Icon } from './Instruments'
import { useBottomSheet } from './useBottomSheet'
import { loadVehicleImage, readVehicleImage, validVin } from './vehicleImage'

const fixed = (value: number | null | undefined, digits = 2) => value == null ? '—' : value.toFixed(digits)

/** A readable platform name: FORD_F_150_MK14 → F 150 MK14. */
export function vehicleName(fingerprint: string | undefined | null, brand?: string | null) {
  if (!fingerprint) return null
  const words = fingerprint.split('_')
  const rest = brand && words[0]?.toLowerCase() === brand.toLowerCase() ? words.slice(1) : words
  return rest.join(' ').replace(/\b([A-Z])([A-Z]+)\b/g, (_, first: string, tail: string) => first + tail.toLowerCase()) || fingerprint
}

/**
 * Ford's render of the paired comma's car (vehicleImage.ts): the saved one at once, then the one for the VIN the comma
 * reports, fetched once per VIN. Null for other brands, before a Ford VIN is known, and in the demo.
 */
export function useVehicleImage(identity: string | null, vehicle: VehicleInfo | null | undefined, enabled: boolean) {
  const [shown, setShown] = useState<{ identity: string; vin: string; image: string | null } | null>(null)
  const vin = vehicle?.brand === 'ford' && validVin(vehicle.vin) ? vehicle.vin : null
  useEffect(() => {
    if (!identity || !enabled) return
    let cancelled = false
    void readVehicleImage(identity).then(record => {
      if (!cancelled && record) setShown(value => value?.identity === identity ? value : { identity, ...record })
    })
    return () => { cancelled = true }
  }, [identity, enabled])
  useEffect(() => {
    if (!identity || !vin || !enabled) return
    let cancelled = false
    void loadVehicleImage(identity, vin).then(image => {
      if (!cancelled) setShown({ identity, vin, image })
    }).catch(() => {})
    return () => { cancelled = true }
  }, [identity, vin, enabled])
  if (!enabled || !shown || shown.identity !== identity) return null
  // A known vehicle shows only its own image: another brand, or a different VIN than the saved one, shows none.
  if (vehicle && (vehicle.brand !== 'ford' || (vehicle.vin && vehicle.vin !== shown.vin))) return null
  return shown.image
}

export function VehicleBadge({ health, image, onOpen }: { health: DeviceHealth | null; image: string | null; onOpen: () => void }) {
  const brand = health?.vehicle?.brand
  return <button type="button" className={`avatar${health ? '' : ' is-offline'}`} onClick={onOpen} aria-label="Vehicle details">
    <span className={`avatar-face${image ? ' has-image' : ''}`}>{image ? <img src={image} alt="" /> :
      brand ? <span className="avatar-brand">{brand.slice(0, 1).toUpperCase()}</span> :
      <Icon name="car" size={20} color="#cfe2ff" stroke={1.8} />}</span>
  </button>
}

function FirmwareRow({ row }: { row: FirmwareInfo }) {
  return <div className="vs-fw-row"><span><b>{row.ecu ?? 'ECU'}</b><small className="mono mute">{row.address}</small></span>
    <span className="mono">{row.version}</span></div>
}

/** The ECU versions the car reported: the ones that identified it, then the ones read only for the logs. */
function Firmware({ rows }: { rows: FirmwareInfo[] }) {
  const used = rows.filter(row => !row.logging)
  const logged = rows.filter(row => row.logging)
  return <>
    <h3 className="vs-h">Firmware<small>{used.length} identified the car</small></h3>
    <div className="gx-panel vs-fw">{used.map(row => <FirmwareRow key={row.ecu + row.address + row.version} row={row} />)}</div>
    {!!logged.length && <details className="vs-fw-more"><summary className="small mute">{logged.length} more read for the logs</summary>
      <div className="gx-panel vs-fw">{logged.map(row => <FirmwareRow key={row.ecu + row.address + row.version} row={row} />)}</div></details>}
  </>
}

export function VehicleSheet({ health, image, onClose }: { health: DeviceHealth | null; image: string | null; onClose: () => void }) {
  const { panel, layer, dismiss } = useBottomSheet(onClose)
  useEffect(() => {
    panel.current?.focus()
    const escape = (event: KeyboardEvent) => { if (event.key === 'Escape') dismiss() }
    document.addEventListener('keydown', escape)
    return () => document.removeEventListener('keydown', escape)
  }, [panel, dismiss])
  const vehicle = health?.vehicle ?? null
  const learned = health?.learned ?? null
  const steering = learned?.steering
  const torque = learned?.torque
  return <div className="gx-sheet-layer" ref={layer} onClick={event => { if (event.target === event.currentTarget) dismiss() }}>
    <div className="gx-sheet full" role="dialog" aria-modal="true" aria-label="Vehicle" tabIndex={-1} ref={panel}>
      <div className="grab" aria-hidden="true" />
      <button type="button" className="gx-btn sheet-close" onClick={() => dismiss()} aria-label="Close"><Icon name="close" size={18} /></button>
      {image && <figure className="vs-render"><img src={image} alt={`${vehicleName(vehicle?.fingerprint, vehicle?.brand) ?? 'Vehicle'} as built`} />
        <figcaption className="small mute">Rendered by Ford for this VIN</figcaption></figure>}
      <div className={`vs-hero${image ? ' with-render' : ''}`}>
        {!image && <span className="vs-mark"><Icon name="car" size={30} color="#cfe2ff" stroke={1.6} /></span>}
        <div><span className="small mute">{vehicle?.brand ? vehicle.brand[0].toUpperCase() + vehicle.brand.slice(1) : 'Vehicle'}</span>
          <div className="vs-name">{vehicleName(vehicle?.fingerprint, vehicle?.brand) ?? 'Not identified yet'}</div>
          <span className="mono mute">{vehicle?.fingerprint ?? 'Start the car with the comma attached to identify it.'}</span></div>
      </div>
      {vehicle?.vin && <div className="gx-panel vs-vin"><span className="small mute">VIN</span><b className="mono">{vehicle.vin}</b></div>}
      {vehicle && <div className="gx-panel vs-facts">
        <div><span className="small mute">Fingerprint</span><b>{vehicle.fuzzy ? 'Fuzzy match' : 'Exact match'}</b></div>
        <div><span className="small mute">Firmware</span><b>{vehicle.firmwareCount} modules</b></div>
        <div><span className="small mute">Steering</span><b>{vehicle.steerControl ?? '—'}</b></div>
        <div><span className="small mute">Longitudinal</span><b>{vehicle.longitudinal ? 'openpilot' : 'Stock'}</b></div>
        <div><span className="small mute">Radar</span><b>{vehicle.radar ? 'Yes' : 'No'}</b></div>
        <div><span className="small mute">Wheelbase</span><b>{vehicle.wheelbase != null ? `${vehicle.wheelbase.toFixed(2)} m` : '—'}</b></div>
      </div>}
      <h3 className="vs-h">Calibration</h3>
      <MountLevel calibration={health?.calibration ?? null} />
      <h3 className="vs-h">Learned values<small>{learned ? learned.source === 'live' ? 'live' : 'saved from the last drive' : ''}</small></h3>
      {!learned ? <p className="mute small">The comma learns these while driving.</p> : <div className="vs-tiles">
        <div className="gx-panel vs-tile"><span className="small mute">Steer ratio</span><span className="num">{fixed(steering?.steerRatio)}</span>
          <span className="small mute">factory {fixed(vehicle?.steerRatio)}</span></div>
        <div className="gx-panel vs-tile"><span className="small mute">Tire stiffness</span><span className="num">{fixed(steering?.stiffness, 3)}</span>
          <span className="small mute">{steering?.valid ? 'valid' : 'not settled'}</span></div>
        <div className="gx-panel vs-tile"><span className="small mute">Angle offset</span><span className="num">{fixed(steering?.angleOffset)}°</span>
          <span className="small mute">average</span></div>
        <div className="gx-panel vs-tile"><span className="small mute">Lateral accel factor</span><span className="num">{fixed(torque?.latAccelFactor)}</span>
          <span className="small mute">{torque ? torque.used ? 'in use' : 'learning' : '—'}{torque?.percent != null ? ` · ${torque.percent}%` : ''}</span></div>
        <div className="gx-panel vs-tile"><span className="small mute">Friction</span><span className="num">{fixed(torque?.friction, 3)}</span>
          <span className="small mute">{torque?.points != null ? `${Math.round(torque.points).toLocaleString()} points` : '—'}</span></div>
        <div className="gx-panel vs-tile"><span className="small mute">Accel offset</span><span className="num">{fixed(torque?.latAccelOffset, 3)}</span>
          <span className="small mute">m/s²</span></div>
      </div>}
      {!!vehicle?.firmware?.length && <Firmware rows={vehicle.firmware} />}
    </div>
  </div>
}
