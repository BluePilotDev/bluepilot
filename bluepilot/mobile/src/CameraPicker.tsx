import { CAMERA_NAMES } from './companionApi'
import type { Camera } from './companionApi'

const CAMERA_DISPLAY_ORDER: Camera[] = ['front', 'wide', 'driver', 'lq']

export function CameraPicker({ cameras, value, onChange, label = 'Camera', disabled = false }: {
  cameras: Camera[]; value: Camera; onChange: (camera: Camera) => void; label?: string; disabled?: boolean
}) {
  const options = CAMERA_DISPLAY_ORDER.filter(camera => cameras.includes(camera))
  if (!options.length) return null
  if (options.length === 1) return <p className="camera-readout"><span>{label}</span> {CAMERA_NAMES[options[0]]}</p>
  return <div className="camera-picker">
    <span aria-hidden="true">{label}</span>
    <div className="segments" role="group" aria-label={label}>
      {options.map(camera => <button key={camera} className="compact" type="button" disabled={disabled}
        aria-pressed={camera === value} onClick={() => { if (camera !== value) onChange(camera) }}>
        {CAMERA_NAMES[camera]}
      </button>)}
    </div>
  </div>
}
