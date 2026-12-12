import './styles/routes.css'

const RATES = [1, 2, 4] as const

/** Play, skip and speed controls shared by every route player. Buttons stay 44 px tall for touch. */
export function RouteTransport({ playing, canPlay, canSkip, onToggle, onSkip, rate, onRate, notice, subject = 'replay' }: {
  playing: boolean; canPlay: boolean; canSkip: boolean; onToggle: () => void; onSkip: (offset: number) => void
  rate?: number; onRate?: (rate: number) => void; notice?: string; subject?: string
}) {
  return <div className="rd-transport">
    <div className="rd-transport-row">
      <button className="secondary compact" type="button" disabled={!canSkip} aria-label="Back 10 seconds" onClick={() => onSkip(-10)}>
        −10s
      </button>
      <button className="compact rd-play" type="button" disabled={!canPlay && !playing} aria-label={`${playing ? 'Pause' : 'Play'} ${subject}`}
              onClick={onToggle}>
        <span aria-hidden="true" className={playing ? 'rd-icon-pause' : 'rd-icon-play'} />{playing ? 'Pause' : 'Play'}
      </button>
      <button className="secondary compact" type="button" disabled={!canSkip} aria-label="Forward 10 seconds" onClick={() => onSkip(10)}>
        +10s
      </button>
      {onRate && rate !== undefined && <label className="rd-rate"><span className="visually-hidden">Playback speed</span>
        <select value={rate} onChange={event => onRate(Number(event.target.value))}>
          {RATES.map(value => <option key={value} value={value}>{value}×</option>)}
        </select>
      </label>}
    </div>
    {notice && <p className="rd-notice" role="status">{notice}</p>}
  </div>
}
