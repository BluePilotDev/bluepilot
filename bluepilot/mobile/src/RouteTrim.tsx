import { useMemo, useState } from 'react'
import type { Camera, ClipRange, DriveClipRange } from './companionApi'
import { CameraPicker } from './CameraPicker'
import { ClipEditor } from './ClipEditor'
import { clipParts, contiguousCameraClips, MAX_EXPORT_CLIPS, MAX_EXPORT_FRAMES, ROAD_FPS, timelineTimeForTrim,
  trimTimeForTimeline } from './driveClip'
import type { DriveTimeline } from './routeTimeline'
import { Segments } from './ScreenUI'

/** Trim and export controls. The playhead comes from the main timeline above, so this panel has no scrubber of its own. */
export function RouteTrim({ drive, number, driveTime, time, duration, clipCamera, clipCameras, cameras, clipSpans, exportJobs, clipOverlay,
                            hasTelemetry, clipKey, disabled, busy, demo, queueCurrent, indexState, onSeekDrive, onSeekClip, onSave }: {
  drive: DriveTimeline; number: number | null; driveTime: number; time: number; duration: number; clipCamera: Camera; clipCameras: Camera[]; cameras: Camera[]
  clipSpans: boolean; exportJobs: boolean; clipOverlay: boolean; hasTelemetry: boolean; clipKey: string; disabled: boolean; busy: boolean
  demo: boolean; queueCurrent: boolean; indexState: string
  onSeekDrive: (time: number) => void; onSeekClip: (time: number) => void; onSave: (range: ClipRange | DriveClipRange) => void
}) {
  const [scope, setScope] = useState<'clip' | 'drive'>('clip')
  const [preferred, setPreferred] = useState<Camera | null>(null)
  const exportCamera = preferred && cameras.includes(preferred) ? preferred :
    cameras.find(item => clipCameras.includes(item)) ?? cameras[0] ?? 'lq'
  const frameTrim = clipSpans && (scope === 'drive' || exportCamera !== 'lq' || clipCamera !== 'lq')
  const group = useMemo(() => contiguousCameraClips(drive, number, exportCamera, scope === 'clip'), [drive, number, exportCamera, scope])
  const end = group.at(-1)

  return <div className="rd-trim">
    {clipSpans && <Segments label="Trim scope" options={[['clip', 'Current clip'], ['drive', 'Across clips']]} value={scope} onChange={setScope} />}
    <CameraPicker label="Export camera" cameras={cameras} value={exportCamera} onChange={setPreferred} disabled={busy} />
    <p className="rd-scope">Move the timeline above to the moment you want, then set the start and end here.</p>
    {frameTrim ? end && number !== null ? <ClipEditor
      key={`drive:${exportCamera}:${scope}:${group[0].segment.clip.number}`}
      duration={(end.offset + end.frames) / ROAD_FPS} time={trimTimeForTimeline(group, number, driveTime)}
      disabled={disabled} busy={busy} demo={demo} queue={exportJobs}
      overlayAvailable={range => exportCamera === 'lq' && (demo || clipParts(group, range).every(part =>
        group.find(item => item.segment.clip.number === part.number)?.segment.clip.drivingOverlay === true))}
      drive={{
        fps: ROAD_FPS, maxFrames: MAX_EXPORT_FRAMES, timeAt: value => timelineTimeForTrim(group, value),
        describe: range => {
          const parts = clipParts(group, range)
          return parts.length > 1 ? `Clips ${parts[0].number + 1}–${parts[parts.length - 1].number + 1}` :
            `Clip ${(parts[0]?.number ?? number) + 1}`
        },
        invalid: range => clipParts(group, range).length > MAX_EXPORT_CLIPS ? 'Choose a range covering up to four neighboring clips.' : null,
      }}
      onSeek={value => onSeekDrive(timelineTimeForTrim(group, value))}
      onSave={range => onSave({ parts: clipParts(group, range), camera: exportCamera, drivingOverlay: range.drivingOverlay,
        onroad: range.onroad })} />
      : <p role="status">{indexState === 'failed' ? 'The drive index is unavailable. Retry it or switch to Current clip.' :
        indexState === 'complete' ? 'This clip has no recorded timing for the selected camera. Choose another clip or camera.' :
        'Reading camera timing for this drive…'}</p>
    : clipCamera === 'lq' && hasTelemetry ? <ClipEditor key={`${clipKey}:${duration}`} duration={duration} time={time}
        disabled={disabled} busy={busy} demo={demo} queue={queueCurrent} overlayAvailable={demo || clipOverlay}
        onSeek={onSeekClip} onSave={range => onSave(range)} />
    : <p>{cameras.length ? 'Select the Low bandwidth camera to trim this recording.' : 'This clip has no supported camera recording.'}</p>}
  </div>
}
