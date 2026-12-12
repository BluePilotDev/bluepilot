import { useEffect, useMemo, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { CAMERA_NAMES, CAMERAS, ROUTE_STORAGE_LABELS } from './companionApi'
import type { Camera, CatalogRoute, ClipRange, ClipTelemetry, DriveClipRange, RouteOverview } from './companionApi'
import { CameraPicker } from './CameraPicker'
import { ClipNavigator } from './ClipNavigator'
import { RecordedRouteManage } from './RecordedRouteManage'
import { DetailTabs, EventList, LogStage, RouteActions, RouteDetailHeader, RouteDetailLayout, RouteStage, StageMessage,
  TelemetryOverview, TimelinePanel } from './RouteDetail'
import type { ActionStatus } from './RouteDetail'
import type { RouteBadge } from './RouteCards'
import { RouteSummary } from './RouteSummary'
import { StageMap } from './RouteCharts'
import { TimeScrubber } from './RouteScrubber'
import { RouteTransport } from './RouteTransport'
import { RouteTrim } from './RouteTrim'
import { currentSample, engagedSpans, prepareTelemetry } from './routeTelemetry'
import { summarizeDriveMetrics } from './routeMetrics'
import { saveClip } from './downloads'
import { demoTelemetry, saveDemoClip } from './demoData'
import { Segments } from './ScreenUI'
import { useTransfers } from './TransferCenter'
import { transferAuthorizedClip, transferClip } from './clipTransfer'
import { useClipPreview } from './useClipPreview'
import { RouteLog } from './RouteLog'
import { RouteLogExport } from './RouteLogExport'
import { sliceClipTelemetry } from './clipRange'
import { createExportDraft } from './exportDrafts'
import { buildDriveTimeline, cameraWindow, logCamera, playbackPosition, timelineGaps } from './routeTimeline'
import { useDriveIndex } from './useDriveIndex'
import { useDriveFilmstrip } from './useRouteFilmstrip'
import type { RecentDrive } from './recentDrives'
import { joinClipTelemetry, ROAD_FPS } from './driveClip'

type DetailTab = 'overview' | 'events' | 'logs' | 'trim'

const DETAIL_TABS = [['overview', 'Overview'], ['events', 'Events'], ['logs', 'Logs'], ['trim', 'Make clip']] as const
const MAX_CACHED_CLIPS = 8
const NEXT_PREVIEW_LEAD_SECONDS = 15
const DEMO_STILL = new URL('./assets/demo-road.jpg', import.meta.url).href

type ClipResult = { key: string; data: ClipTelemetry }

export function RecordedRoute({ connection, identity, route, title, demo, active, lookup, onRetryLookup, bookmarked, onBookmark,
                                onBack, managing, onManage, onDownloads, savedDrive, onCacheDrive, onRemoved }: {
  connection: CompanionConnection | null; identity: string; route: CatalogRoute; title: string; demo: boolean; active: boolean
  lookup?: 'searching' | 'waiting' | 'failed' | 'missing'; onRetryLookup: () => void
  bookmarked: boolean; onBookmark: () => void; onBack: () => void; managing: boolean; onManage: (value: boolean) => void; onDownloads?: () => void
  savedDrive?: RecentDrive; onCacheDrive: (drive: RecentDrive) => void
  onRemoved?: () => void
}) {
  const { run } = useTransfers()
  const [initial] = useState(savedDrive)
  const [overview, setOverview] = useState<RouteOverview | null>(initial?.overview ?? null)
  const [bound, setBound] = useState<CompanionConnection | null>(null)
  const [number, setNumber] = useState<number | null>(initial?.logs.at(-1)?.number ?? initial?.overview.clips[0]?.number ?? null)
  const [camera, setCamera] = useState<Camera>(initial?.logs.at(-1)?.camera ?? 'lq')
  const [preferredVideoCamera, setPreferredVideoCamera] = useState<Camera>('lq')
  const [result, setResult] = useState<ClipResult | null>(null)
  const [cache] = useState(() => new Map<string, ClipTelemetry>(initial?.logs.map(log => [`${log.number}:${log.camera}`, log.data])))
  const [time, setTime] = useState(0)
  const [gapTime, setGapTime] = useState<number | null>(null)
  const [error, setError] = useState('')
  const [loadingClip, setLoadingClip] = useState(false)
  const [routeRetry, setRouteRetry] = useState(0)
  const [clipRetry, setClipRetry] = useState(0)
  const [downloading, setDownloading] = useState(false)
  const [downloadStatus, setDownloadStatus] = useState<ActionStatus | null>(null)
  const [tab, setTab] = useState<DetailTab>('overview')
  const [playing, setPlaying] = useState(false)
  const [rate, setRate] = useState(1)
  const [playbackNotice, setPlaybackNotice] = useState('')
  const [replaySource, setReplaySource] = useState<'logs' | 'video'>('logs')
  const [videoMetadata, setVideoMetadata] = useState<{ url: string; duration: number } | null>(null)
  const [videoError, setVideoError] = useState('')
  const video = useRef<HTMLVideoElement>(null)
  const timeRef = useRef(0)
  const pendingVideoTime = useRef<{ camera: Camera; time: number } | null>(null)
  timeRef.current = time

  useEffect(() => {
    if (!connection) return
    const request = new AbortController()
    setError('')
    setBound(null)
    connection.getRouteOverview(route, request.signal).then(updated => {
      if (request.signal.aborted) return
      setOverview(updated)
      setNumber(previous => updated.clips.some(clip => previous === clip.number) ? previous : updated.clips[0]?.number ?? null)
      setBound(connection)
    }).catch(() => {
      if (!request.signal.aborted) setError('Could not open this drive. Refresh the recording and try again.')
    })
    return () => request.abort()
  }, [connection, route, routeRetry])

  const clipsByNumber = useMemo(() => new Map(overview?.clips.map(item => [item.number, item])), [overview])
  const clip = number === null ? undefined : clipsByNumber.get(number)
  const cameraOptions = CAMERAS.filter(item => clip?.cameras.includes(item))
  const driveCameras = useMemo(() => new Set(overview?.clips.flatMap(item => item.cameras) ?? route.cameras), [overview, route.cameras])
  const videoMode = !demo && replaySource === 'video'
  const supportedCameras: Camera[] = overview?.previewCameras ?? ['lq']
  const playableCameras = supportedCameras.filter(item => driveCameras.has(item))
  const videoCamera = playableCameras.includes(preferredVideoCamera) ? preferredVideoCamera : playableCameras[0] ?? 'lq'
  const previewCamera = videoMode ? videoCamera : 'lq'
  const clipCamera = videoMode ? videoCamera : logCamera(clip, camera)
  const selectedKey = `${number}:${clipCamera}`
  const ready = Boolean(connection && bound === connection)
  const videoAvailable = Boolean(clip?.cameras.includes(previewCamera) && playableCameras.includes(previewCamera))
  const selectedIndex = overview?.clips.findIndex(item => item.number === number) ?? -1
  const previousClip = overview && selectedIndex > 0 ? overview.clips.slice(0, selectedIndex)
    .filter(candidate => !videoMode || candidate.cameras.includes(videoCamera)).at(-1)?.number : undefined
  const nextClip = overview && selectedIndex >= 0 ? overview.clips.slice(selectedIndex + 1)
    .find(candidate => !videoMode || candidate.cameras.includes(videoCamera))?.number : undefined
  const preloadNext = playing && !downloading && !videoError && videoMetadata &&
    (videoMetadata.duration - time) / rate <= NEXT_PREVIEW_LEAD_SECONDS
  const preview = useClipPreview(active && videoMode && !managing && gapTime === null, videoAvailable ? number : null,
    previewCamera, ready ? connection : null, preloadNext ? nextClip : undefined, videoMetadata?.url)
  const videoUrl = preview.file?.url ?? null
  const videoDuration = videoMetadata?.url === videoUrl ? videoMetadata.duration : 0
  const hasActivityTimeline = overview?.activityTimeline === true

  useEffect(() => {
    if (number === null) return
    const saved = cache.get(selectedKey)
    if (saved) {
      cache.delete(selectedKey)
      cache.set(selectedKey, saved)
      setError('')
      setResult({ key: selectedKey, data: saved })
      if (!videoMode && saved.duration > 0) setTime(previous => Math.min(previous, saved.duration))
      setLoadingClip(false)
      if (!hasActivityTimeline || saved.activity) return
    }
    if (!connection || bound !== connection) return
    setError('')
    const request = new AbortController()
    setLoadingClip(true)
    connection.getRouteClip(number, clipCamera, request.signal).then(data => {
      if (request.signal.aborted) return
      if (!saved && cache.size >= MAX_CACHED_CLIPS) {
        const oldest = cache.keys().next().value
        if (oldest) cache.delete(oldest)
      }
      cache.set(selectedKey, data)
      setResult({ key: selectedKey, data })
      if (!videoMode && data.duration > 0) setTime(previous => Math.min(previous, data.duration))
    }).catch(() => {
      if (!request.signal.aborted) setError('Could not read telemetry for this clip.')
    }).finally(() => {
      if (!request.signal.aborted) setLoadingClip(false)
    })
    return () => request.abort()
  }, [bound, cache, connection, hasActivityTimeline, number, clipCamera, selectedKey, clipRetry, videoMode])

  const telemetry = result?.key === selectedKey ? result.data : null
  const index = useDriveIndex(ready ? connection : null, route, overview, active && !managing, initial)
  const lastCached = useRef<{ overview: RouteOverview; result: ClipResult | null; complete: boolean; clips: number }>()
  useEffect(() => {
    if (!active || !ready || !overview || demo) return
    const complete = index.state === 'complete'
    const previous = lastCached.current
    if (previous?.overview === overview && previous.result === result &&
        (!complete || previous.complete && previous.clips === index.timing.size)) return
    lastCached.current = { overview, result, complete, clips: index.timing.size }
    const known = new Set(overview.clips.map(clip => clip.number))
    const logs = [...cache].flatMap(([key, data]) => {
      const [clip, track] = key.split(':')
      const number = Number(clip)
      const camera = CAMERAS.find(camera => camera === track)
      return known.has(number) && camera ? [{ number, camera, data }] : []
    })
    onCacheDrive({ route, overview, logs, checkedAt: Date.now(), thumbnail: initial?.thumbnail,
      timing: [...index.timing.values()].filter(clip => known.has(clip.number)), timingComplete: complete })
  }, [active, cache, demo, index.state, index.timing, initial, onCacheDrive, overview, ready, result, route])
  const drive = useMemo(() => buildDriveTimeline(overview?.clips ?? [], index.timing), [overview, index.timing])
  const statistics = useMemo(() => overview?.routeMetrics ?
    summarizeDriveMetrics(overview.clips, index.timing, overview.metric) : null, [overview, index.timing])
  const details = statistics ? { ...overview?.details, ...statistics.details } : overview?.details ?? null
  const segment = drive.segments.find(item => item.clip.number === number)
  const localStart = segment ? (segment.timing?.startMs !== undefined && telemetry?.startMs !== undefined ?
    segment.start + (telemetry.startMs - segment.timing.startMs) / 1000 : cameraWindow(segment, clipCamera).start) : 0
  const driveTime = gapTime ?? (localStart + time)
  const filmstrip = useDriveFilmstrip(drive, route.baseName,
    ready && active && !managing && overview?.clipThumbnails ? connection : null,
    demo, active && videoMode && number !== null && videoUrl ? { number, camera: videoCamera, url: videoUrl } : null)
  const gaps = useMemo(() => timelineGaps(drive, videoMode, videoCamera), [drive, videoMode, videoCamera])
  const exportChoices = (overview?.exportCameras ?? ['lq']).filter(item => driveCameras.has(item))
  const roadFrames = segment?.timing?.cameraFrames?.lq ?? segment?.timing?.roadFrames ?? 0
  const queueCurrent = overview?.exportJobs === true && roadFrames > 0
  const afterGap = gapTime === null ? undefined : drive.segments.find(item => videoMode ?
    item.clip.cameras.includes(videoCamera) && cameraWindow(item, videoCamera).start > gapTime : item.start > gapTime)
  const duration = videoMode && videoDuration ? videoDuration : (telemetry?.duration ?? 0)
  const ended = (videoMode ? videoDuration > 0 : telemetry !== null) && time >= duration
  function canVisitClip(candidate: number) {
    const target = clipsByNumber.get(candidate)
    if (videoMode) return Boolean(target?.cameras.includes(videoCamera) && (ready || preview.has(candidate, videoCamera)))
    return ready || cache.has(`${candidate}:${logCamera(target, camera)}`)
  }
  const canPlayNext = nextClip !== undefined && canVisitClip(nextClip)
  const loading = Boolean(connection && !error && (!ready || loadingClip)) || lookup === 'searching'
  const signals = useMemo(() => telemetry ? prepareTelemetry(telemetry.points, telemetry.duration) : null, [telemetry])
  const engaged = signals && currentSample(signals.engagement, time)?.value
  const speed = signals && currentSample(signals.speed, time)?.value
  const driveEngagement = useMemo(() => {
    if (!drive.duration) return telemetry ? engagedSpans(telemetry.points, telemetry.duration) : []
    return drive.segments.flatMap(item => {
      const track = videoMode ? videoCamera : logCamera(item.clip, camera)
      const data = cache.get(`${item.clip.number}:${track}`)
      if (!data) return []
      const offset = item.timing?.startMs !== undefined && data.startMs !== undefined ?
        item.start + (data.startMs - item.timing.startMs) / 1000 : cameraWindow(item, track).start
      return engagedSpans(data.points, data.duration).map(span => ({ start: offset + span.start, end: offset + span.end }))
    })
    // The clip cache is a mutable map; a new result is what signals that it gained an entry.
  }, [cache, camera, drive, result, telemetry, videoCamera, videoMode])

  useEffect(() => {
    const pending = pendingVideoTime.current
    if (!videoMode || !pending || pending.camera !== videoCamera) return
    const selected = playbackPosition(drive, pending.time, 'video', videoCamera)
    if (!selected?.segment.timing?.cameras?.[videoCamera] && index.state !== 'complete' && index.state !== 'failed') return
    pendingVideoTime.current = null
    if (!selected) {
      setGapTime(pending.time)
      return
    }
    timeRef.current = selected.time
    if (selected.segment.clip.number === number && video.current?.readyState) video.current.currentTime = selected.time
    setTime(selected.time)
    setNumber(selected.segment.clip.number)
    setGapTime(null)
  }, [drive, index.state, number, videoCamera, videoMode])

  useEffect(() => {
    function pauseInBackground() {
      if (document.visibilityState !== 'visible') setPlaying(false)
    }
    document.addEventListener('visibilitychange', pauseInBackground)
    return () => document.removeEventListener('visibilitychange', pauseInBackground)
  }, [])

  useEffect(() => {
    if (videoMode || !active || loading || !playing || ended || !duration || error) return
    let previous = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      const elapsed = (now - previous) * rate / 1000
      previous = now
      setTime(value => Math.min(duration, value + elapsed))
    }, 125)
    return () => clearInterval(timer)
  }, [active, duration, ended, error, loading, playing, rate, videoMode])

  useEffect(() => {
    if (!playing) return
    if (!active || managing || (!videoMode && error)) {
      setPlaying(false)
      return
    }
    if (!ended || (!videoMode && loading) || number === null) return
    if (canPlayNext && nextClip !== undefined) {
      const skipped = nextClip - number - 1
      const notices = [
        !duration ? `Clip ${number + 1} has no timed samples.` : '',
        skipped > 0 && videoMode ? `Skipped ${skipped} ${skipped === 1 ? 'clip' : 'clips'} without this camera.` : '',
        skipped > 0 && !videoMode ? `Skipped ${skipped} missing ${skipped === 1 ? 'clip' : 'clips'}.` : '',
      ]
      setPlaybackNotice(notices.filter(Boolean).join(' '))
      setTime(0)
      setNumber(nextClip)
    } else {
      setPlaying(false)
      setPlaybackNotice(nextClip === undefined ? 'End of recording.' : 'Reconnect to play the next clip.')
    }
  }, [active, canPlayNext, duration, ended, error, loading, managing, nextClip, number, playing, videoMode])

  useEffect(() => {
    setVideoError('')
  }, [videoUrl, number])

  useEffect(() => {
    const element = video.current
    if (!element || !videoDuration) return
    element.playbackRate = rate
    if (!active || !playing || videoError) {
      element.pause()
      return
    }
    let current = true
    void element.play().catch(() => {
      if (!current) return
      setVideoError('Could not start road video playback.')
      setPlaying(false)
    })
    return () => {
      current = false
      element.pause()
    }
  }, [active, playing, rate, videoDuration, videoError, videoUrl])

  function seek(value: number) {
    pendingVideoTime.current = null
    const target = Math.min(duration, Math.max(0, value))
    timeRef.current = target
    setTime(target)
    if (videoMode && video.current && videoDuration) video.current.currentTime = target
  }

  function seekDrive(value: number) {
    pendingVideoTime.current = null
    const target = Math.min(drive.duration, Math.max(0, value))
    const position = playbackPosition(drive, target, videoMode ? 'video' : 'logs', videoMode ? videoCamera : camera)
    setPlaybackNotice('')
    if (!position) {
      setPlaying(false)
      setGapTime(target)
      return
    }
    const next = position.segment.clip.number
    if (next !== number && !canVisitClip(next)) {
      setPlaybackNotice('Reconnect to load this part of the drive.')
      return
    }
    setGapTime(null)
    if (next === number && duration) {
      seek(target - localStart)
    } else {
      timeRef.current = position.time
      setTime(position.time)
      setNumber(next)
    }
  }

  function goToLogTime(preferred: Camera) {
    pendingVideoTime.current = null
    const position = playbackPosition(drive, driveTime, 'logs', preferred)
    if (!position) {
      setGapTime(driveTime)
      return
    }
    setGapTime(null)
    timeRef.current = position.time
    setTime(position.time)
    setNumber(position.segment.clip.number)
  }

  function changeReplaySource(source: 'logs' | 'video') {
    if (source === replaySource) return
    setPlaying(false)
    setPlaybackNotice('')
    if (source === 'video') goToVideoTime(videoCamera)
    else goToLogTime(camera)
    setReplaySource(source)
  }

  function goToVideoTime(camera: Camera) {
    const target = playbackPosition(drive, driveTime, 'video', camera)
    pendingVideoTime.current = !target?.segment.timing?.cameras?.[camera] && overview?.timeline &&
      index.state !== 'complete' && index.state !== 'failed' ? { camera, time: driveTime } : null
    if (!target) {
      setGapTime(driveTime)
      return
    }
    timeRef.current = target.time
    setTime(target.time)
    setNumber(target.segment.clip.number)
    setGapTime(null)
  }

  function selectClip(newNumber: number) {
    if (newNumber === number && gapTime === null) return
    pendingVideoTime.current = null
    setPlaying(false)
    setPlaybackNotice('')
    setGapTime(null)
    setTime(0)
    setNumber(newNumber)
  }

  function reload() {
    setError('')
    if (ready) setClipRetry(value => value + 1)
    else setRouteRetry(value => value + 1)
  }

  async function download(range?: ClipRange | DriveClipRange) {
    const across = range && 'parts' in range ? range : undefined
    const localRange = range && 'start' in range ? range : undefined
    const cameraTrack = range ? across?.camera ?? 'lq' : previewCamera
    const anchor = across?.parts[0]?.number ?? clip?.number
    if (anchor === undefined || !overview || downloading || preview.loading || (!across && !clip?.cameras.includes(cameraTrack))) return
    const queued = overview.exportJobs ? across ?? (queueCurrent && localRange ? {
      parts: [{
        number: anchor, startFrame: Math.ceil(localRange.start * ROAD_FPS),
        endFrame: Math.min(roadFrames, Math.ceil(localRange.end * ROAD_FPS)),
      }], drivingOverlay: localRange.drivingOverlay, onroad: localRange.onroad,
    } : undefined) : undefined
    const exportSpan = queued ?? across
    const last = exportSpan?.parts.at(-1)?.number
    const buffered = range ? null : preview.file
    if (!buffered && (!connection || !ready)) return
    setDownloading(true)
    setDownloadStatus(null)
    const collectInfo = async () => {
      const logs = new Map<number, ClipTelemetry>()
      for (const item of exportSpan?.parts ?? [{ number: anchor }]) {
        const cached = cache.get(`${item.number}:${cameraTrack}`) ?? (item.number === number && clipCamera === cameraTrack ? telemetry : null)
        const log = cached ?? (demo ? demoTelemetry(item.number) : await connection?.getRouteClip(item.number, cameraTrack).catch(() => null))
        if (log) logs.set(item.number, log)
      }
      const summary = logs.get(anchor) ?? { points: [], events: [], duration: 0 }
      const timing = index.timing.get(anchor)
      const cameraClock = timing?.cameras?.[cameraTrack]
      const lastClip = overview.clips.at(-1)?.number ?? anchor
      return {
        timestamp: route.timestamp, number: anchor, metric: overview.metric, range: localRange,
        camera: cameraTrack === 'lq' ? undefined : cameraTrack,
        span: exportSpan && last !== undefined ? { last, camera: cameraTrack, drivingOverlay: exportSpan.drivingOverlay,
          onroad: exportSpan.onroad } : undefined,
        recording: !range ? { device: identity, route: route.baseName, last: lastClip, clock: cameraClock ? {
          firstMs: summary.startMs ?? cameraClock[0], endMs: cameraClock[1],
          originMs: index.timing.get(0)?.startMs,
          driveEndMs: index.state === 'complete' ? index.timing.get(lastClip)?.endMs : undefined,
        } : undefined } : undefined,
        telemetry: exportSpan ? joinClipTelemetry(exportSpan.parts, logs) : localRange ? sliceClipTelemetry(summary, localRange) : summary,
      }
    }
    try {
      if (queued && connection) {
        const id = createExportDraft(connection.identity, demo, await collectInfo())
        await connection.queueExport(id, queued)
        setDownloadStatus({ message: 'Export queued on the comma. Check Downloads for its progress.', failed: false })
        return
      }
      await run(`${title} · ${range?.drivingOverlay ? 'Driving overlay' : range ? 'Trim from clip' : 'Clip'} ${anchor + 1}`, async () => {
        if (buffered) {
          await buffered.save(collectInfo())
          return
        }
        const info = await collectInfo()
        if (demo) {
          await new Promise(resolve => setTimeout(resolve, 450))
          saveDemoClip(info)
        } else if (connection && !range && cameraTrack !== 'lq') {
          await transferAuthorizedClip(connection, () => connection.authorizeCameraPreview(anchor, cameraTrack),
            (grant, timeout) => saveClip(grant, info, timeout))
        } else if (connection) {
          await transferClip(connection, anchor, range, (grant, timeout) => saveClip(grant, info, timeout))
        }
      }, { demo, localCopy: buffered !== null })
      setDownloadStatus({ message: range?.drivingOverlay ? 'Driving overlay saved in Downloads.' :
        range ? 'Trimmed clip saved in Downloads.' : `Clip ${anchor + 1} saved in Downloads.`, failed: false })
    } catch (cause) {
      setDownloadStatus({ message: cause instanceof Error ? cause.message : 'Could not download the clip.', failed: true })
    } finally {
      setDownloading(false)
    }
  }

  function togglePlayback() {
    if (!playing) {
      pendingVideoTime.current = null
      if (ended) seek(0)
      setPlaybackNotice('')
    }
    setPlaying(!playing)
  }

  function changeVideoCamera(next: Camera) {
    setPlaying(false)
    setPlaybackNotice('')
    goToVideoTime(next)
    setPreferredVideoCamera(next)
  }

  function changeLogCamera(next: Camera) {
    setPlaying(false)
    setPlaybackNotice('')
    goToLogTime(next)
    setCamera(next)
  }

  if (managing) return <RecordedRouteManage connection={connection} ready={ready && active} route={route} title={title}
    overview={overview} demo={demo} busy={downloading} storageKey={routeRetry} onOverview={setOverview}
    onBack={() => onManage(false)} onRemoved={onRemoved} onPartialRemoval={() => setRouteRetry(value => value + 1)} />

  const metric = overview?.metric ?? false
  const driveStats = details?.driveStats
  const driveEvents = drive.events.length ? drive.events : segment ? (telemetry?.events ?? []).map(event => ({
    ...event, number: segment.clip.number, time: localStart + event.time,
  })) : []
  const wholeDrive = drive.duration > 0
  const mediaReady = videoMode ? videoDuration > 0 && !videoError : duration > 0 && !loading
  const badges: RouteBadge[] = [
    ...(bookmarked ? [{ label: 'Bookmarked', tone: 'accent' as const }] : []),
    ...(overview?.keepLonger ? [{ label: 'Keep longer', tone: 'periwinkle' as const }] : []),
    ...(route.storage ? [{ label: ROUTE_STORAGE_LABELS[route.storage] }] : []),
  ]
  const places = [details?.startLocation, details?.endLocation].filter(Boolean).join(' → ')
  const readout = speed == null ? null : `${Math.round(speed * (metric ? 3.6 : 2.23694))} ${metric ? 'km/h' : 'mph'}`

  const header = <RouteDetailHeader back="Routes" onBack={onBack} title={title} subtitle={places || undefined} badges={badges}
    stats={[
      ['Clips', overview?.clips.length ?? route.segments],
      ...(details?.distance ? [['Distance', details.distance] as [string, string]] : []),
      ...(driveStats?.opEngagedPercent != null ? [['Engaged', `${Math.round(driveStats.opEngagedPercent)}%`] as [string, string]] : []),
      ...(driveStats?.alertCount != null ? [['Alerts', driveStats.alertCount] as [string, number]] : []),
    ]}>
    {statistics && statistics.coverage.clips > 0 && overview && statistics.coverage.clips < overview.clips.length &&
      <p className="rd-note">Statistics from {statistics.coverage.clips} of {overview.clips.length} clips.</p>}
    {lookup === 'waiting' && <p className="rd-note" role="status">Drive lookup will resume when the download finishes.</p>}
    {lookup === 'missing' && <p className="rd-note" role="status">This recording is no longer in the comma’s catalog.</p>}
    {lookup === 'failed' && <p className="rd-note error" role="alert">Could not find this drive over Bluetooth.
      <button className="text-button" type="button" onClick={onRetryLookup}>Retry drive lookup</button>
    </p>}
    {!connection && !lookup && <p className="rd-note" role="status">{telemetry || preview.file ? 'Loaded clips are available offline. Connect to load more.' :
      overview ? 'Drive details are available offline. Connect to load clips.' : 'Connect to the comma to load this drive.'}</p>}
  </RouteDetailHeader>

  const stageReadout = telemetry && <span className="rd-stage-readout">
    <span><small>Speed</small><b>{readout ?? '—'}</b></span>
    <span><small>Assist</small><b className={engaged ? 'on' : undefined}>{engaged == null ? '—' : engaged ? 'Engaged' : 'Off'}</b></span>
  </span>
  const stageLabel = videoMode ? CAMERA_NAMES[videoCamera] : demo && replaySource === 'video' ? 'Sample camera still' :
    number === null ? undefined : `Log replay · Clip ${number + 1}`
  const hasTrace = Boolean(telemetry && telemetry.points.filter(point => point.position).length > 1)
  const player = <RouteStage label={gapTime === null ? stageLabel : undefined}
    map={gapTime === null && telemetry && hasTrace ?
      <StageMap points={telemetry.points} duration={telemetry.duration} time={time} /> : undefined} controls={<>
    <Segments label="Replay source" options={[['logs', 'Log replay'], ['video', demo ? 'Sample video' : 'Video']]}
              value={replaySource} onChange={changeReplaySource} />
    {videoMode && playableCameras.length > 1 &&
      <CameraPicker label="Video camera" cameras={playableCameras} value={videoCamera} onChange={changeVideoCamera} />}
  </>}>
    {gapTime !== null ? <StageMessage title={videoMode ? 'No video from this camera at this time' : 'No recording at this time'}>
      {afterGap && <button className="secondary compact" type="button" disabled={!canVisitClip(afterGap.clip.number)}
                           onClick={() => seekDrive(videoMode ? cameraWindow(afterGap, videoCamera).start : afterGap.start)}>
        Skip to next recorded clip
      </button>}
    </StageMessage> : demo && replaySource === 'video' ? <>
      <img src={DEMO_STILL} alt="Synthetic road-camera still from a fictional highway" />{stageReadout}</>
    : videoMode ? <>
      {videoUrl && !videoError && <video key={videoUrl} ref={video} src={videoUrl} playsInline muted preload="metadata"
        aria-label="Recorded camera video"
        onLoadedMetadata={event => {
          const element = event.currentTarget
          if (!Number.isFinite(element.duration) || element.duration <= 0) return
          const start = Math.min(timeRef.current, element.duration)
          element.currentTime = start
          setTime(start)
          setVideoMetadata({ url: videoUrl, duration: element.duration })
        }}
        onTimeUpdate={event => setTime(event.currentTarget.currentTime)}
        onEnded={event => setTime(event.currentTarget.duration)}
        onClick={() => { if (videoDuration) togglePlayback() }}
        onError={() => { setVideoError('Could not play this video.'); setPlaying(false) }} />}
      {!videoUrl && !preview.error && <StageMessage title={!videoAvailable ? 'No video from this camera' : 'Loading video'}>
        <p>{!videoAvailable ? 'Video from this camera is unavailable for this clip.' :
          preview.stage === 'checking-wifi' ? 'Looking for your comma over Wi-Fi…' :
          preview.stage === 'joining-hotspot' ? 'Joining the comma hotspot. Approve the Wi-Fi prompt if it appears.' :
          preview.stage === 'loading-video' ? 'Loading video over Wi-Fi…' :
          ready ? 'Preparing video…' : 'Connect to your parked comma to load video.'}</p>
        {preview.loading && <button className="text-button" type="button" onClick={() => changeReplaySource('logs')}>
          {preview.stage === 'joining-hotspot' ? 'Cancel Wi-Fi join' : 'Cancel video load'}
        </button>}
      </StageMessage>}
      {(preview.error || videoError) && <StageMessage title="Video unavailable" tone="error">
        <p>{preview.error || videoError}</p>
        {preview.wifiError && <p>Connect your phone and comma to the same Wi-Fi, then retry.</p>}
        <div className="button-row">
          <button className="secondary compact" type="button" disabled={!ready || preview.loading} onClick={() => {
            setPlaying(false)
            setVideoError('')
            preview.retry()
          }}>Retry video</button>
          <button className="text-button" type="button" onClick={() => changeReplaySource('logs')}>Use log replay</button>
        </div>
      </StageMessage>}
      {videoUrl && !videoError && stageReadout}
    </> : error ? <StageMessage title="Recording unavailable" tone="error">
      <p>{error}</p>
      <button className="secondary compact" type="button" onClick={reload}>Retry</button>
    </StageMessage> : loading && !telemetry ? <StageMessage title={lookup === 'searching' ? 'Finding this drive' : 'Reading recording'}>
      <p>{lookup === 'searching' ? 'Finding this drive on the comma…' : 'Reading recording over Bluetooth…'}</p>
    </StageMessage> : telemetry ? <LogStage telemetry={telemetry} time={time} metric={metric} />
    : <StageMessage title="Choose a clip"><p>{overview?.clips.length ? 'Pick a clip below to replay its logs.' : 'This drive has no clips yet.'}</p></StageMessage>}
  </RouteStage>

  const timeline = (wholeDrive || duration > 0 || overview) && <TimelinePanel>
    {wholeDrive ? <TimeScrubber duration={drive.duration} time={driveTime} events={driveEvents} onSeek={seekDrive}
                                drive={{ gaps, estimated: drive.estimated }} frames={filmstrip} engaged={driveEngagement} /> :
      duration > 0 && <TimeScrubber time={time} duration={duration} events={telemetry?.events ?? []} onSeek={seek}
                                    engaged={driveEngagement} />}
    {index.state === 'failed' && <button className="text-button" type="button" onClick={index.retry}>Retry drive index</button>}
    {(wholeDrive || duration > 0 || playing) && <RouteTransport playing={playing} onToggle={togglePlayback}
      canPlay={gapTime === null && mediaReady} canSkip={wholeDrive ? ready || mediaReady : mediaReady}
      onSkip={offset => wholeDrive ? seekDrive(driveTime + offset) : seek(time + offset)}
      rate={rate} onRate={setRate} notice={playbackNotice} subject={videoMode ? 'video' : 'log replay'} />}
    {overview && <ClipNavigator track gap={gapTime !== null} value={number === null ? null : String(number)}
      items={overview.clips.map(item => ({ key: String(item.number), number: item.number, label: `Clip ${item.number + 1}`,
        disabled: !canVisitClip(item.number) }))}
      previous={previousClip !== undefined && canVisitClip(previousClip) ? String(previousClip) : undefined}
      next={canPlayNext && nextClip !== undefined ? String(nextClip) : undefined}
      onSelect={key => selectClip(Number(key))} />}
  </TimelinePanel>

  const clipScope = number === null ? undefined : `Charts show clip ${number + 1}${videoMode ? ` on the ${CAMERA_NAMES[videoCamera]} clock` : ''}.`
  const tabs = <DetailTabs label="Drive analysis" options={DETAIL_TABS} value={tab} onChange={value => setTab(value)}>
    {tab === 'overview' && <>
      {gapTime === null ? <TelemetryOverview telemetry={telemetry} time={time} duration={duration} metric={metric} scope={clipScope}
        empty={loading ? 'Reading telemetry…' : number === null ? 'Choose a clip to see its telemetry.' : undefined} /> :
        <p className="rd-empty">Move the timeline to a recorded clip to see its telemetry.</p>}
      {overview && <RouteSummary details={details} route={route} logs={statistics ? {
        coverage: statistics.coverage, total: overview.clips.length, state: index.state, retry: index.retry,
      } : undefined} />}
    </>}
    {tab === 'events' && (wholeDrive ?
      <EventList events={driveEvents.map(event => ({ ...event, detail: [event.detail, `Clip ${event.number + 1}`].filter(Boolean).join(', ') }))} time={driveTime} onSeek={seekDrive}
                 empty={index.state === 'loading' ? 'Indexing drive events…' : 'No events were recorded on this drive.'} /> :
      <EventList events={telemetry?.events ?? []} time={time} onSeek={seek}
                 empty={telemetry ? 'No events were recorded in this clip.' : 'Load a clip to see its events.'} />)}
    {tab === 'logs' && <>
      {!videoMode && gapTime === null && cameraOptions.length > 1 &&
        <CameraPicker label="Sync logs to camera" cameras={cameraOptions} value={clipCamera} disabled={!ready} onChange={changeLogCamera} />}
      {gapTime === null && telemetry ? <RouteLog telemetry={telemetry} time={time} metric={metric} onSeek={seek} /> :
        <p className="rd-empty">{gapTime !== null ? 'No logs were recorded at this time.' : loading ? 'Reading logs…' : 'Load a clip to read its logs.'}</p>}
    </>}
    {tab === 'trim' && overview && <RouteTrim drive={drive} number={number} driveTime={driveTime} time={time} duration={duration}
      clipCamera={clipCamera} clipCameras={clip?.cameras ?? []} cameras={exportChoices} clipSpans={overview.clipSpans === true}
      exportJobs={overview.exportJobs === true} clipOverlay={clip?.drivingOverlay === true} hasTelemetry={telemetry !== null}
      clipKey={selectedKey} disabled={!ready || loading} busy={downloading} demo={demo} queueCurrent={queueCurrent}
      indexState={index.state} onSeekDrive={seekDrive} onSeekClip={seek} onSave={range => void download(range)} />}
    {tab === 'trim' && !overview && <p className="rd-empty">Connect to the comma to make a clip.</p>}
  </DetailTabs>

  const actions = <RouteActions status={downloadStatus} onDownloads={onDownloads} note={<>
    {gapTime === null && overview && clip && !videoMode && !clip.cameras.includes('lq') && !demo &&
      <p className="rd-note">This clip has no low-bandwidth road recording available for download.</p>}
    {active && overview?.logExport && number !== null &&
      <RouteLogExport key={number} route={route.baseName} clip={number} connection={ready ? connection : null} />}
  </>}>
    {gapTime === null && videoAvailable && <button className="compact" type="button"
      disabled={downloading || preview.loading || (!preview.file && (!ready || loading))} onClick={() => void download()}>
      {downloading ? 'Saving…' : demo ? 'Save demo clip' : preview.file ? 'Save video to Downloads' : 'Download clip over Wi-Fi'}
    </button>}
    <button className="secondary compact" type="button" aria-pressed={bookmarked} onClick={onBookmark}>
      {bookmarked ? 'Remove bookmark' : 'Bookmark on this phone'}
    </button>
    <button className="secondary compact" type="button" onClick={() => { setPlaying(false); onManage(true) }}>Manage recording</button>
  </RouteActions>

  return <RouteDetailLayout header={header} player={player} timeline={timeline} tabs={tabs} actions={actions} />
}
