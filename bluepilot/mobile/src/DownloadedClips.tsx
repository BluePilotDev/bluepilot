import { Capacitor } from '@capacitor/core'
import { useEffect, useMemo, useRef, useState } from 'react'
import { importSavedClips, removeSavedClip, savedClips, savedClipUrl, shareSavedClip, shareSavedDrive } from './downloads'
import type { ClipImportResult, SavedClip } from './downloads'
import { ClipNavigator } from './ClipNavigator'
import { DetailTabs, EventList, RouteActions, RouteDetailHeader, RouteDetailLayout, RouteStage, StageMessage, TelemetryOverview,
  TimelinePanel } from './RouteDetail'
import { RouteLog } from './RouteLog'
import { TimeScrubber } from './RouteScrubber'
import { RouteTransport } from './RouteTransport'
import { clock, engagedSpans } from './routeTelemetry'
import { captureVideoPoster, FILMSTRIP_FRAME_COUNT, useLocalFilmstrip } from './useRouteFilmstrip'
import { CAMERA_NAMES } from './companionApi'
import { CameraPicker } from './CameraPicker'
import type { Camera } from './companionApi'
import type { CompanionConnection } from './bluetooth'
import { ExportsPanel } from './ExportsPanel'
import { DEMO_DOWNLOADS } from './demoData'
import { RouteCard, RouteDayList, RouteListEmpty, RouteListError, RouteListHeader, RouteListLoading, ThumbnailPlaceholder } from './RouteCards'
import type { RouteBadge } from './RouteCards'
import { durationLabel, groupByDay, parseTime, plural } from './routeFormat'
import { ConfirmAction, ScreenBack, ScreenMessage, displayBytes } from './ScreenUI'
import { useScrollMemory } from './useScrollMemory'
import { buildSavedReplay, savedCamera, savedDriveKey, savedWindowAt } from './savedReplay'
import { useTransfers } from './TransferCenter'
import './styles/routes.css'

const dateFormat = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
const DETAIL_TABS = [['overview', 'Overview'], ['events', 'Events'], ['logs', 'Logs']] as const
const timeFormat = new Intl.DateTimeFormat(undefined, { hour: 'numeric', minute: '2-digit' })
const DEMO_POSTER = new URL('./assets/demo-road.jpg', import.meta.url).href

type LibraryEntry = { key: string; time: number | null; clips: SavedClip[]; open: SavedClip; drive: boolean }

function ClipPoster({ clip, demo }: { clip: SavedClip; demo: boolean }) {
  const element = useRef<HTMLSpanElement>(null)
  const [image, setImage] = useState<string | null>(demo ? DEMO_POSTER : null)
  useEffect(() => {
    const target = element.current
    if (demo || !target || !Capacitor.isNativePlatform()) return
    const request = new AbortController()
    const observer = new IntersectionObserver(([entry]) => {
      if (!entry.isIntersecting) return
      observer.disconnect()
      void captureVideoPoster(clip.id, () => savedClipUrl(clip.id), request.signal).then(setImage).catch(() => {})
    })
    observer.observe(target)
    return () => {
      observer.disconnect()
      request.abort()
    }
  }, [clip.id, demo])
  return <span ref={element} className="rt-thumb">
    {image ? <img src={image} alt="" decoding="async" /> : <ThumbnailPlaceholder label={CAMERA_NAMES[savedCamera(clip)]} />}
  </span>
}

function clipTitle(clip: SavedClip) {
  const date = new Date(clip.timestamp)
  return Number.isNaN(date.getTime()) ? 'Recorded drive' : dateFormat.format(date)
}

function clipLabel(clip: SavedClip) {
  return clip.span && clip.span.last > clip.number ? `Clips ${clip.number + 1}–${clip.span.last + 1}` : `Clip ${clip.number + 1}`
}

function clipFormat(clip: SavedClip) {
  if (clip.span?.onroad) return 'Comma screen'
  if (clip.span?.drivingOverlay || clip.range?.drivingOverlay) return 'Driving overlay'
  if (savedDriveKey(clip) || clip.span?.camera || clip.camera) return CAMERA_NAMES[savedCamera(clip)]
  return clip.range || clip.span ? 'Trimmed copy' : 'Available offline'
}

function DownloadedClipPlayer({ initial, clips, demo, active, onBack, onDelete }: {
  initial: SavedClip; clips: SavedClip[]; demo: boolean; active: boolean; onBack: () => void; onDelete: (id: string) => void
}) {
  const [clipId, setClipId] = useState(initial.id)
  const clip = clips.find(item => item.id === clipId) ?? initial
  const driveKey = savedDriveKey(clip)
  const drive = driveKey !== null
  const driveClips = useMemo(() => driveKey ? clips.filter(item => savedDriveKey(item) === driveKey) : [], [clips, driveKey])
  const [source, setSource] = useState<{ id: string; url: string } | null>(null)
  const [time, setTime] = useState(0)
  const [durations, setDurations] = useState<ReadonlyMap<string, number>>(new Map())
  const [gap, setGap] = useState<number | null>(null)
  const [error, setError] = useState('')
  const [notice, setNotice] = useState('')
  const [tab, setTab] = useState<'overview' | 'events' | 'logs'>('overview')
  const [rate, setRate] = useState(1)
  const [confirmation, setConfirmation] = useState<'remove' | 'timeline' | 'drive' | null>(null)
  const [removing, setRemoving] = useState(false)
  const [sharing, setSharing] = useState(false)
  const driveRequest = useRef<AbortController | null>(null)
  const [shareProgress, setShareProgress] = useState<number | null>(null)
  const [playing, setPlaying] = useState(false)
  const video = useRef<HTMLVideoElement>(null)
  const planned = useRef<{ id: string; time: number; play: boolean } | null>(null)
  const wantsPlayback = useRef(false)
  const url = source?.id === clip.id ? source.url : ''
  const duration = durations.get(clip.id) ?? clip.telemetry.duration
  const ended = duration > 0 && time >= duration
  const locked = confirmation !== null || removing || sharing
  const replay = useMemo(() => drive ? buildSavedReplay(clips, clip, durations) : null, [clip, clips, drive, durations])
  const copies = useMemo(() => driveClips.filter(item => item.number === clip.number &&
    savedCamera(item) === savedCamera(clip)), [clip, driveClips])
  const current = replay?.windows.find(item => item.clip.id === clip.id)
  const position = replay?.windows.findIndex(item => item.clip.id === clip.id) ?? -1
  const previous = replay?.windows[position - 1]
  const next = replay?.windows[position + 1]
  const driveTime = gap ?? ((current?.start ?? 0) + time)
  const thumbnails = useLocalFilmstrip(active && gap === null ? url : null)
  const driveFrames = Array.from({ length: FILMSTRIP_FRAME_COUNT }, (_, index) => {
    const second = (index + .5) * (replay?.duration ?? 0) / FILMSTRIP_FRAME_COUNT
    if (!current || second < current.start || second >= current.end) return {}
    const frame = Math.floor((second - current.start) / (current.end - current.start) * thumbnails.length)
    return { image: thumbnails[frame] }
  })

  useEffect(() => {
    if (demo) return
    let current = true
    setError('')
    savedClipUrl(clip.id).then(result => { if (current) setSource({ id: clip.id, url: result }) })
      .catch(() => {
        if (!current) return
        wantsPlayback.current = false
        planned.current = null
        setPlaying(false)
        setError('The video file is unavailable on this phone.')
      })
    return () => { current = false }
  }, [clip.id, demo])

  useEffect(() => {
    function pause() {
      wantsPlayback.current = false
      if (planned.current) planned.current.play = false
      video.current?.pause()
      setPlaying(false)
    }
    function visibility() {
      if (document.visibilityState !== 'visible') pause()
    }
    if (!active) pause()
    document.addEventListener('visibilitychange', visibility)
    return () => document.removeEventListener('visibilitychange', visibility)
  }, [active])

  useEffect(() => () => driveRequest.current?.abort(), [active])

  useEffect(() => {
    if (!active || !demo || !playing || ended || !duration) return
    let elapsed = performance.now()
    const timer = setInterval(() => {
      const next = performance.now()
      const delta = (next - elapsed) / 1000
      elapsed = next
      setTime(value => Math.min(duration, value + delta))
    }, 125)
    return () => clearInterval(timer)
  }, [active, demo, duration, ended, playing])

  function play(element: HTMLVideoElement) {
    if (!active || document.visibilityState !== 'visible') return
    const movie = element.src
    void element.play().catch(() => {
      if (element !== video.current || element.src !== movie || !wantsPlayback.current) return
      wantsPlayback.current = false
      setPlaying(false)
      setNotice('Tap play to continue.')
    })
  }

  function openClip(target: SavedClip, seconds: number, autoplay = false) {
    setGap(null)
    setTime(seconds)
    wantsPlayback.current = autoplay
    if (demo) {
      setClipId(target.id)
      setPlaying(autoplay)
      return
    }
    const element = video.current
    if (target.id === clip.id && url && element && element.readyState >= HTMLMediaElement.HAVE_METADATA) {
      planned.current = null
      element.currentTime = Math.min(seconds, element.duration)
      if (autoplay) {
        if (element.paused) play(element)
      } else element.pause()
      return
    }
    planned.current = { id: target.id, time: seconds, play: autoplay }
    setClipId(target.id)
    if (!autoplay) element?.pause()
  }

  function seekClip(seconds: number) {
    openClip(clip, Math.max(0, Math.min(seconds, duration)), wantsPlayback.current)
  }

  function seekDrive(seconds: number) {
    if (!replay || locked) return
    setNotice('')
    const value = Math.max(0, Math.min(seconds, replay.duration))
    const target = savedWindowAt(replay.windows, value)
    if (target) {
      openClip(target.clip, value - target.start, wantsPlayback.current)
    } else {
      wantsPlayback.current = false
      planned.current = null
      video.current?.pause()
      setPlaying(false)
      setGap(value)
    }
  }

  function changeCamera(camera: Camera) {
    const key = savedDriveKey(clip)
    const target = clips.find(item => savedDriveKey(item) === key && savedCamera(item) === camera)
    if (!target || !key) return
    const track = buildSavedReplay(clips, target, durations)
    const value = Math.min(driveTime, track.duration)
    const match = savedWindowAt(track.windows, value)
    const next = match ?? track.windows.find(item => item.start > value) ?? track.windows.at(-1)
    if (!next) return
    setNotice('')
    openClip(next.clip, match ? value - next.start : 0, Boolean(match) && wantsPlayback.current)
    if (!match) setGap(value)
  }

  function step(target: SavedClip) {
    setNotice('')
    openClip(target, 0, wantsPlayback.current)
  }

  function advance() {
    if (!wantsPlayback.current || !active || document.visibilityState !== 'visible') return
    if (!next || locked) {
      wantsPlayback.current = false
      setPlaying(false)
      return
    }
    const omitted = next.clip.number - clip.number - 1
    setNotice(omitted > 0 ? `Skipped ${omitted} unsaved ${omitted === 1 ? 'clip' : 'clips'}.` : '')
    openClip(next.clip, 0, true)
  }

  useEffect(() => {
    if (demo && playing && ended) advance()
    // End-of-clip is the only trigger. Changing clips starts the next timer from the requested position.
  }, [demo, ended, playing, clip.id])

  function confirmFileAction(action: NonNullable<typeof confirmation>) {
    wantsPlayback.current = false
    video.current?.pause()
    setPlaying(false)
    setError('')
    setConfirmation(action)
  }

  async function share(includeTimeline = false) {
    setSharing(true)
    setError('')
    try {
      await shareSavedClip(clip, includeTimeline)
    } catch (cause) {
      setError(cause instanceof Error ? cause.message : 'Could not share this MP4.')
    } finally {
      setConfirmation(null)
      setSharing(false)
    }
  }

  async function shareDrive() {
    if (driveRequest.current) return
    const request = new AbortController()
    driveRequest.current = request
    setSharing(true)
    setShareProgress(0)
    try {
      await shareSavedDrive(driveClips, request.signal, setShareProgress)
    } catch (cause) {
      if (!request.signal.aborted) setError(cause instanceof Error ? cause.message : 'Could not share this saved drive.')
    } finally {
      driveRequest.current = null
      setShareProgress(null)
      setConfirmation(null)
      setSharing(false)
    }
  }

  async function remove() {
    setRemoving(true)
    try {
      if (demo) {
        const index = DEMO_DOWNLOADS.findIndex(item => item.id === clip.id)
        if (index !== -1) DEMO_DOWNLOADS.splice(index, 1)
      } else {
        await removeSavedClip(clip.id)
      }
      onDelete(clip.id)
    } catch {
      setError('Could not remove the saved clip.')
      setRemoving(false)
    }
  }

  useEffect(() => {
    const element = video.current
    if (!element) return
    element.defaultPlaybackRate = rate
    element.playbackRate = rate
  }, [rate, url])

  function togglePlayback() {
    if (locked) return
    setNotice('')
    if (demo) {
      if (ended) setTime(0)
      wantsPlayback.current = ended || !playing
      setPlaying(wantsPlayback.current)
      return
    }
    const element = video.current
    if (!element || !url) return
    if (element.paused) {
      wantsPlayback.current = true
      if (element.ended) element.currentTime = 0
      play(element)
    } else {
      wantsPlayback.current = false
      element.pause()
    }
  }

  const afterGap = gap === null ? undefined : replay?.windows.find(item => item.start > gap)
  const engaged = useMemo(() => replay ? replay.windows.flatMap(item => engagedSpans(item.clip.telemetry.points, item.clip.telemetry.duration)
    .map(span => ({ start: item.start + span.start, end: Math.min(item.end, item.start + span.end) }))) :
    engagedSpans(clip.telemetry.points, clip.telemetry.duration), [clip, replay])
  const totalBytes = (drive ? driveClips : [clip]).reduce((total, item) => total + (item.bytes ?? 0), 0)
  const camera = savedCamera(clip)
  const native = Capacitor.isNativePlatform()

  const header = <RouteDetailHeader back="Downloads" onBack={onBack} title={clipTitle(clip)} subtitle={`${clipLabel(clip)} · ${clipFormat(clip)}`}
    stats={[
      ['Duration', clock(replay?.duration ?? duration)],
      ...(drive ? [['Saved clips', driveClips.length] as [string, number]] : []),
      ...(totalBytes ? [['Size', displayBytes(totalBytes)] as [string, string]] : []),
      ...(clip.telemetry.events.length ? [['Events', replay?.events.length ?? clip.telemetry.events.length] as [string, number]] : []),
    ]} />

  const player = <RouteStage label={gap === null ? demo ? 'Sample camera still' : CAMERA_NAMES[camera] : undefined}
    controls={replay && replay.cameras.length > 1 ? <CameraPicker label="Saved camera" cameras={replay.cameras} value={camera}
                                                                  onChange={changeCamera} disabled={locked} /> : undefined}>
    {gap !== null ? <StageMessage title="This section isn’t saved">
      {afterGap && <button className="secondary compact" type="button" disabled={locked} onClick={() => step(afterGap.clip)}>
        Open next saved clip
      </button>}
    </StageMessage> : demo ? <img src={DEMO_POSTER} alt="Synthetic road-camera still from a fictional highway" /> : <>
      {!url && !error && <StageMessage title="Opening saved video" />}
      {error && !url && <StageMessage title="Video unavailable" tone="error"><p>{error}</p></StageMessage>}
    </>}
    {!demo && <video ref={video} src={url || undefined} playsInline preload="metadata" hidden={!url || gap !== null} aria-label="Saved video"
      onClick={togglePlayback}
      onTimeUpdate={event => { if (!planned.current && url) setTime(event.currentTarget.currentTime) }}
      onLoadedMetadata={event => {
        if (!url) return
        const element = event.currentTarget
        element.playbackRate = rate
        if (!Number.isFinite(element.duration) || element.duration <= 0) return
        setDurations(previous => new Map(previous).set(clip.id, element.duration))
        const target = planned.current
        if (target?.id !== clip.id) return
        planned.current = null
        element.currentTime = Math.min(target.time, element.duration)
        if (target.play) play(element)
      }}
      onPlay={() => { wantsPlayback.current = true; setPlaying(true) }}
      onPause={event => {
        setPlaying(false)
        if (!event.currentTarget.ended && event.currentTarget.currentTime + .03 < event.currentTarget.duration && !planned.current) {
          wantsPlayback.current = false
        }
      }}
      onEnded={advance}
      onError={() => {
        if (!url) return
        wantsPlayback.current = false
        planned.current = null
        setError('Could not play the saved video.')
      }} />}
  </RouteStage>

  const items = replay?.windows.map(item => ({ key: item.clip.id, number: item.clip.number, label: clipLabel(item.clip) })) ?? []
  const timeline = <TimelinePanel>
    {replay ? <TimeScrubber time={driveTime} duration={replay.duration} events={replay.events} onSeek={seekDrive} drive={replay}
                            engaged={engaged} frames={thumbnails.length ? driveFrames : undefined} /> :
      <TimeScrubber time={time} duration={duration} events={clip.telemetry.events} onSeek={seekClip} engaged={engaged}
                    frames={thumbnails.length ? thumbnails.map(image => ({ image })) : undefined} />}
    <RouteTransport playing={playing && !ended} onToggle={togglePlayback} canPlay={gap === null && !locked && (demo || Boolean(url))}
      canSkip={!locked && (demo || Boolean(url) || gap !== null)} subject={demo ? 'sample timeline' : 'saved video'}
      onSkip={offset => replay ? seekDrive(driveTime + offset) : seekClip(time + offset)}
      rate={demo ? undefined : rate} onRate={demo ? undefined : setRate} notice={notice} />
    {replay && <ClipNavigator label="Saved clip" items={items} value={clip.id} gap={gap !== null}
      previous={!locked && previous ? previous.clip.id : undefined} next={!locked && next ? next.clip.id : undefined}
      onSelect={key => {
        const target = replay.windows.find(item => item.clip.id === key)
        if (target) step(target.clip)
      }}>
      {copies.length > 1 && gap === null && <label className="field rd-copy">Saved copy
        <select disabled={locked} value={clip.id} onChange={event => {
          const target = copies.find(item => item.id === event.target.value)
          if (target) openClip(target, time, wantsPlayback.current)
        }}>
          {copies.map((item, index) => <option key={item.id} value={item.id}>Copy {index + 1} · {displayBytes(item.bytes ?? 0)}</option>)}
        </select>
      </label>}
    </ClipNavigator>}
  </TimelinePanel>

  const tabs = <DetailTabs label="Saved clip analysis" options={DETAIL_TABS} value={tab} onChange={setTab}>
    {tab === 'overview' && (gap === null ? <TelemetryOverview key={clip.id} telemetry={clip.telemetry} time={time} duration={duration}
      metric={clip.metric} scope={replay ? `Charts show ${clipLabel(clip).toLowerCase()}.` : undefined} /> :
      <p className="rd-empty">Move the timeline to a saved clip to see its telemetry.</p>)}
    {tab === 'events' && (replay ?
      <EventList events={replay.events} time={driveTime} onSeek={seekDrive} empty="No events were saved with this drive." /> :
      <EventList events={clip.telemetry.events} time={time} onSeek={seekClip} empty="No events were saved with this clip." />)}
    {tab === 'logs' && (gap === null ? <RouteLog telemetry={clip.telemetry} time={time} metric={clip.metric} onSeek={seekClip} /> :
      <p className="rd-empty">No logs were saved for this time.</p>)}
  </DetailTabs>

  const confirm = confirmation === 'drive' ? shareProgress === null ?
    <ConfirmAction title="Share saved drive?" action={`Share ${driveClips.length} MP4s`}
      description={`Prepare ${displayBytes(driveClips.reduce((total, item) => total + (item.bytes ?? 0), 0))} of saved video from all saved cameras. Each file includes its available timeline, events, and GPS positions.`}
      onCancel={() => setConfirmation(null)} onConfirm={() => void shareDrive()} /> :
    <ScreenMessage title="Sharing saved drive">
      <p role="status">{shareProgress < driveClips.length ? `Preparing files · ${shareProgress} of ${driveClips.length}` : 'Opening share sheet…'}</p>
      {shareProgress < driveClips.length && <button className="text-button" type="button"
        onClick={() => driveRequest.current?.abort()}>Cancel preparation</button>}
    </ScreenMessage> :
    confirmation === 'remove' ? <ConfirmAction title="Remove this download?" action="Remove download" busy={removing}
      description={demo ? 'This sample clip will be removed from the demo library.' : 'The offline copy of this clip will be removed from your phone.'}
      onCancel={() => setConfirmation(null)} onConfirm={() => void remove()} /> :
    confirmation === 'timeline' ? <ConfirmAction title="Share clip with timeline?" action="Share clip" busy={sharing}
      description="The MP4 includes the recorded timeline, events, and any saved GPS positions. Another Companion install can import them from this file."
      onCancel={() => setConfirmation(null)} onConfirm={() => void share(true)} /> : null

  const actions = <RouteActions status={error && url ? { message: error, failed: true } : null} note={<>
    {confirm}
    {!demo && !native && <p className="rd-note">Sharing opens in the installed iOS or Android app.</p>}
  </>}>
    {!demo && url && native && <>
      <button className="compact" type="button" disabled={locked} onClick={() => void share()}>{sharing ? 'Opening share sheet…' : 'Share MP4'}</button>
      <button className="secondary compact" type="button" disabled={locked} onClick={() => confirmFileAction('timeline')}>Share with timeline</button>
    </>}
    {!demo && driveClips.length > 1 && native &&
      <button className="secondary compact" type="button" disabled={locked} onClick={() => confirmFileAction('drive')}>Share saved drive</button>}
    <button className="secondary compact danger" type="button" disabled={locked} onClick={() => confirmFileAction('remove')}>
      Remove from this phone
    </button>
  </RouteActions>

  return <section className="rd-source" aria-label={drive ? 'Downloaded drive' : 'Downloaded clip'}>
    <RouteDetailLayout header={header} player={player} timeline={timeline} tabs={tabs} actions={actions} />
  </section>
}

export function DownloadedClips({ demo, active, selectedClip, onSelect, onDetailChange, connection, identity, onStorage }: {
  demo: boolean; active: boolean; selectedClip: string | null; onSelect: (clip: string | null) => void
  onDetailChange: (open: boolean) => void; connection: CompanionConnection | null; identity: string | null; onStorage: () => void
}) {
  const { transfers } = useTransfers()
  const lastSaved = transfers.find(item => item.demo === demo && item.state === 'saved')?.id
  const [clips, setClips] = useState<SavedClip[] | null>(null)
  const selected = clips?.find(clip => clip.id === selectedClip)
  const [error, setError] = useState('')
  const [query, setQuery] = useState('')
  const picker = useRef<HTMLInputElement>(null)
  const importRequest = useRef<AbortController | null>(null)
  const [importProgress, setImportProgress] = useState<{ completed: number; total: number } | null>(null)
  const [importResult, setImportResult] = useState<ClipImportResult | null>(null)
  const [libraryRevision, setLibraryRevision] = useState(0)
  const detail = selected !== undefined
  const anchor = useRef<HTMLDivElement>(null)
  const rememberScroll = useScrollMemory(anchor, detail, active)

  useEffect(() => {
    onDetailChange(detail)
    return () => onDetailChange(false)
  }, [detail, onDetailChange])

  useEffect(() => {
    if (demo) {
      setClips([...DEMO_DOWNLOADS])
      return
    }
    let current = true
    savedClips().then(result => {
      if (current) { setClips(result); setError('') }
    }).catch(() => { if (current) setError('Could not open downloads on this phone.') })
    return () => { current = false }
  }, [demo, lastSaved, libraryRevision])

  useEffect(() => () => importRequest.current?.abort(), [])

  async function importClips(files: File[]) {
    if (demo || !files.length || importRequest.current) return
    const request = new AbortController()
    importRequest.current = request
    setImportResult(null)
    setImportProgress({ completed: 0, total: files.length })
    try {
      const result = await importSavedClips(files, request.signal, completed => setImportProgress({ completed, total: files.length }))
      if (result.added > 0) {
        setLibraryRevision(value => value + 1)
        setQuery('')
      }
      setImportResult(result)
    } finally {
      importRequest.current = null
      setImportProgress(null)
    }
  }

  const entries = useMemo(() => {
    const drives = new Map<string, SavedClip[]>()
    const singles: SavedClip[] = []
    for (const clip of clips ?? []) {
      const key = savedDriveKey(clip)
      if (!key) singles.push(clip)
      else {
        const group = drives.get(key)
        if (group) group.push(clip)
        else drives.set(key, [clip])
      }
    }
    const needle = query.trim().toLowerCase()
    const matches = (clip: SavedClip) => `${clipTitle(clip)} ${clipLabel(clip)} ${clipFormat(clip)}`.toLowerCase().includes(needle)
    const listed: LibraryEntry[] = [
      ...[...drives].flatMap(([key, group]) => {
        const ordered = [...group].sort((a, b) => a.number - b.number)
        const match = ordered.find(matches)
        return match ? [{ key, time: parseTime(match.timestamp), clips: ordered, open: match, drive: true }] : []
      }),
      ...singles.filter(matches).map(clip => ({ key: clip.id, time: parseTime(clip.timestamp), clips: [clip], open: clip, drive: false })),
    ]
    return listed.sort((a, b) => (b.time ?? -Infinity) - (a.time ?? -Infinity))
  }, [clips, query])
  const groups = useMemo(() => groupByDay(entries, entry => entry.time), [entries])
  const totalBytes = clips?.reduce((total, clip) => total + (clip.bytes ?? 0), 0) ?? 0

  function renderEntry(entry: LibraryEntry) {
    const { clips: parts, open, drive } = entry
    const cameras = [...new Set(parts.map(savedCamera))].map(camera => CAMERA_NAMES[camera])
    const segments = new Set(parts.map(item => item.number)).size
    const seconds = parts.reduce((total, item) => total + item.telemetry.duration, 0)
    const bytes = parts.reduce((total, item) => total + (item.bytes ?? 0), 0)
    const alerts = parts.reduce((total, item) => total + item.telemetry.events.filter(event => event.kind === 'alert').length, 0)
    const format = clipFormat(open)
    const badges: RouteBadge[] = [
      ...(drive ? cameras.map(label => ({ label, tone: 'accent' as const })) :
        [{ label: format, tone: format === 'Driving overlay' ? 'periwinkle' as const : 'accent' as const }]),
      ...(alerts ? [{ label: plural(alerts, 'alert'), tone: 'gold' as const }] : []),
    ]
    return <RouteCard title={entry.time === null ? 'Recorded drive' : timeFormat.format(entry.time)}
      subtitle={drive ? `${plural(segments, 'saved clip')} from this drive` : clipLabel(open)}
      facts={[durationLabel(seconds), displayBytes(bytes)].filter(Boolean)} badges={badges}
      onOpen={() => { rememberScroll(); onSelect(open.id) }} thumbnail={<ClipPoster clip={open} demo={demo} />} />
  }

  return <div ref={anchor} className="rt-source">
    {selected && clips ? <DownloadedClipPlayer key={selected.id} initial={selected} clips={clips} demo={demo} active={active}
      onBack={() => onSelect(null)} onDelete={id => {
        setClips(current => current?.filter(clip => clip.id !== id) ?? [])
        onSelect(null)
      }} /> : <>
      <ExportsPanel connection={connection} identity={identity} demo={demo} active={active} saved={clips} />
      <section className="rt-list" aria-label="Saved on this phone">
        <RouteListHeader title="On this phone" action={<button className="text-button" type="button" onClick={onStorage}>Storage</button>}
          stats={clips?.length ? [['Saved drives', entries.filter(entry => entry.drive).length],
            ['Clips', clips.length], ['On phone', displayBytes(totalBytes)]] : undefined}>
          {!demo && <div className="button-row">
            <button className="secondary compact" type="button" disabled={importProgress !== null}
              onClick={() => picker.current?.click()}>Import clips</button>
          </div>}
        </RouteListHeader>
        {!demo && <input ref={picker} type="file" aria-label="Clip MP4 files" accept=".mp4,video/mp4" hidden multiple onChange={event => {
          const files = Array.from(event.target.files ?? [])
          event.target.value = ''
          void importClips(files)
        }} />}
        {importProgress && !demo && <div className="rt-notice rt-progress">
          <span role="status">Importing clips · {importProgress.completed} of {importProgress.total} checked</span>
          <button className="text-button" type="button" onClick={() => importRequest.current?.abort()}>Stop import</button>
        </div>}
        {importResult && !demo && <div className="inline-feedback">
          <p role="status">{[
            importResult.cancelled && 'Import stopped',
            importResult.added > 0 && `${importResult.added} ${importResult.added === 1 ? 'clip' : 'clips'} added`,
            importResult.existing > 0 && `${importResult.existing} already in Downloads`,
            importResult.failures.length > 0 && `${importResult.failures.length} couldn’t import`,
          ].filter(Boolean).join(' · ')}</p>
          {importResult.failures.length > 0 && <details>
            <summary>Files that couldn’t be imported</summary>
            <ul className="activity-list">{importResult.failures.map((file, index) => <li key={index}>
              <div><strong>{file.name}</strong><small>{file.message}</small></div>
            </li>)}</ul>
          </details>}
        </div>}
        {!!clips?.length && <div className="rt-filters rt-filters-single">
          <label className="field rt-search">Find a download
            <input type="search" value={query} onChange={event => setQuery(event.target.value)} placeholder="Date, camera, or clip number" />
          </label>
        </div>}
        {groups.length > 0 && <RouteDayList groups={groups} label="Downloads by day" render={renderEntry} itemKey={entry => entry.key} />}
        {!clips && !error && <RouteListLoading label="Opening downloads" />}
        {clips?.length === 0 && <RouteListEmpty title="No downloads yet">
          <p>Save a clip from a recorded or uploaded drive to watch it here offline.</p>
        </RouteListEmpty>}
        {!!clips?.length && !entries.length && <RouteListEmpty title="No downloads match this search" />}
        {error && <RouteListError message={error} retryLabel="Retry downloads" onRetry={() => setLibraryRevision(value => value + 1)} />}
      </section>
    </>}
  </div>
}
