import { useState } from 'react'
import type { ClipRange } from './companionApi'
import { rangeAroundPlayhead } from './clipRange'
import { clock } from './routeTelemetry'
import { Segments } from './ScreenUI'

export function ClipEditor({ duration, time, disabled, busy, demo, overlayAvailable, onSeek, onSave, drive, queue }: {
  duration: number; time: number; disabled: boolean; busy: boolean; demo: boolean; overlayAvailable: boolean | ((range: ClipRange) => boolean)
  onSeek: (time: number) => void; onSave: (range: ClipRange) => void
  queue?: boolean
  drive?: { fps: number; maxFrames: number; timeAt: (seconds: number) => number;
    describe: (range: ClipRange) => string; invalid: (range: ClipRange) => string | null }
}) {
  const units = drive?.fps ?? 8
  const minimum = units / 2
  const maximum = drive?.maxFrames ?? 511
  const initial = rangeAroundPlayhead(duration, time, units, drive ? Number.POSITIVE_INFINITY : maximum)
  const { last } = initial
  const [start, setStart] = useState(initial.start)
  const [end, setEnd] = useState(initial.end)
  const [format, setFormat] = useState<'camera' | 'overlay' | 'onroad'>('camera')
  const at = Math.min(last, Math.max(0, Math.round(time * units)))
  const range: ClipRange = { start: start / units, end: end / units }
  const allowOverlay = typeof overlayAvailable === 'function' ? overlayAvailable(range) : overlayAvailable
  const overlay = allowOverlay && format === 'overlay'
  // The comma renders its own screen as a queued export only: it takes a minute or two.
  const onroad = allowOverlay && queue === true && format === 'onroad'
  const problem = drive?.invalid(range)
  const display = (seconds: number) => {
    if (!drive) return `${seconds.toFixed(2)}s`
    const centiseconds = Math.round(drive.timeAt(seconds) * 100)
    return `${clock(centiseconds / 100)}.${String(centiseconds % 100).padStart(2, '0')}`
  }

  if (last < minimum) return <p>At least half a second of timed road footage is required.</p>

  return <div className="clip-editor">
    <div className="section-heading">
      <h3>Trim footage</h3>
      <span className="status-label">{(range.end - range.start).toFixed(2)}s selected</span>
    </div>
    <div className="trim-track" role="img" aria-label={`Selected range ${display(range.start)} to ${display(range.end)}`}>
      <span style={{ left: `${start / last * 100}%`, width: `${(end - start) / last * 100}%` }} />
    </div>
    <div className="trim-fields">
      <label className="field">Start <output>{display(range.start)}</output>
        <input type="range" min={Math.max(0, end - maximum)} max={end - minimum} value={start} aria-valuetext={display(range.start)}
               onChange={event => { setStart(event.target.valueAsNumber); onSeek(event.target.valueAsNumber / units) }} />
      </label>
      <label className="field">End <output>{display(range.end)}</output>
        <input type="range" min={start + minimum} max={Math.min(last, start + maximum)} value={end} aria-valuetext={display(range.end)}
               onChange={event => { setEnd(event.target.valueAsNumber); onSeek(event.target.valueAsNumber / units) }} />
      </label>
    </div>
    <div className="button-row">
      <button className="secondary compact" type="button" disabled={at > end - minimum || at < end - maximum}
              onClick={() => setStart(at)}>Start at {clock(drive ? drive.timeAt(at / units) : time)}</button>
      <button className="secondary compact" type="button" disabled={at < start + minimum || at > start + maximum}
              onClick={() => setEnd(at)}>End at {clock(drive ? drive.timeAt(at / units) : time)}</button>
    </div>
    {drive && <p className="freshness-note">{drive.describe(range)}</p>}
    {allowOverlay && <Segments label="Clip format" options={[['camera', 'Camera only'], ['overlay', 'Driving overlay'],
                                                            ...(queue ? [['onroad', 'Comma screen'] as const] : [])]}
                                  value={format} onChange={setFormat} />}
    {problem && <p className="inline-feedback error" role="status">{problem}</p>}
    <button className="compact" type="button" disabled={disabled || busy || !!problem}
            onClick={() => onSave({ ...range, ...(overlay ? { drivingOverlay: true } : onroad ? { onroad: true } : {}) })}>
      {busy ? queue ? 'Submitting…' : overlay ? 'Rendering clip…' : 'Saving…' :
        queue ? 'Create export' : demo ? 'Save demo trim' : 'Save MP4 over Wi-Fi'}
    </button>
    <p className="freshness-note">{onroad ?
      'The comma draws its own driving screen over the road camera, from the drive’s full log. A minute takes about two.' :
      overlay ? 'Adds the recorded path, available lane and lead markers, and driving status to the video.' :
      'The trimmed copy keeps its log signals and event tags in Downloads.'}</p>
  </div>
}
