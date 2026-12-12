import { Capacitor } from '@capacitor/core'
import { KeychainAccess, SecureStorage } from '@aparajita/capacitor-secure-storage'
import { useCallback, useEffect, useMemo, useRef, useState } from 'react'
import type { FormEvent } from 'react'
import { CloudDownload } from './CloudDownload'
import { CloudSessionExpired, commaConnectRoute, commaDevices, commaRoute, commaRouteEvents, commaRoutes, commaVideo, EVENT_BATCH,
  isCommaToken } from './commaCloud'
import type { CloudRoute, CloudRouteMetadata } from './commaCloud'
import { clearCloudLibrary, cloudAccount, emptyCloudLibrary, mergeCloudRoutes, readCloudLibrary, retainCloudEvents,
  saveCloudLibrary } from './cloudLibrary'
import type { CloudAccount } from './cloudLibrary'
import { cloudEngagement, cloudTimeline } from './cloudTimeline'
import type { CloudSegmentEvents } from './cloudTimeline'
import { RouteCard, RouteDayList, RouteListEmpty, RouteListError, RouteListHeader, RouteListLoading, ThumbnailPlaceholder } from './RouteCards'
import type { RouteBadge } from './RouteCards'
import { durationLabel, groupByDay, plural, timeRange } from './routeFormat'
import { DetailTabs, EventList, RouteActions, RouteDetailHeader, RouteDetailLayout, RouteStage, StageMessage, TimelinePanel } from './RouteDetail'
import { RouteTransport } from './RouteTransport'
import { ScreenMessage } from './ScreenUI'
import { useScrollMemory } from './useScrollMemory'
import { clock } from './routeTelemetry'
import { TimeScrubber } from './RouteScrubber'
import './styles/routes.css'

const KEY = 'commaCloudToken'
const date = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
const EMPTY_SEGMENTS: number[] = []
const EMPTY_FILES: CloudSegmentEvents[] = []
const DETAIL_TABS = [['overview', 'Overview'], ['events', 'Events']] as const
const DEMO_STILL = new URL('./assets/demo-road.jpg', import.meta.url).href

const DEMO_ROUTES: CloudRouteMetadata[] = [{
  fullname: '0000000000000000|2026-05-09--15-12-00', start_time_utc_millis: Date.UTC(2026, 4, 9, 15, 12),
  end_time_utc_millis: Date.UTC(2026, 4, 9, 15, 24), segment_numbers: Array.from({ length: 12 }, (_, i) => i),
}]
const DEMO_FILES: CloudSegmentEvents[] = [{
  segment: 0, firstFrame: 0, states: [{ time: 3, enabled: true }, { time: 43, enabled: false }],
  markers: [{ time: 28, kind: 'alert', name: 'Steering required' }, { time: 33, kind: 'tag', name: 'Driver bookmark' }],
}]

function CloudDrive({ route, account, cached, saveEvents, demo, active, onBack, onDownloads }: {
  route: CloudRouteMetadata; account: CloudAccount | null; cached: CloudSegmentEvents[]
  saveEvents: (scope: string, route: string, files: CloudSegmentEvents[]) => void
  demo: boolean; active: boolean; onBack: () => void; onDownloads: () => void
}) {
  const player = useRef<HTMLVideoElement>(null)
  const wantedTime = useRef<number | null>(null)
  const [videoError, setVideoError] = useState(false)
  const [time, setTime] = useState(0)
  const [ticket, setTicket] = useState<CloudRoute | null>(null)
  const [ticketError, setTicketError] = useState('')
  const [requesting, setRequesting] = useState(false)
  const [retry, setRetry] = useState(0)
  const ticketAttempt = useRef<number | null>(null)
  const [newFiles, setNewFiles] = useState<CloudSegmentEvents[]>([])
  const [missing, setMissing] = useState<number[]>([])
  const [batch, setBatch] = useState(0)
  const [loadingEvents, setLoadingEvents] = useState(false)
  const eventAttempt = useRef<{ ticket: CloudRoute; batch: number } | null>(null)
  const [tab, setTab] = useState<'overview' | 'events'>('overview')
  const [playing, setPlaying] = useState(false)
  const [rate, setRate] = useState(1)

  const recording = ticket ?? route
  const numbers = recording.segment_numbers ?? EMPTY_SEGMENTS
  const duration = (recording.end_time_utc_millis - recording.start_time_utc_millis) / 1000
  const url = ticket ? commaVideo(ticket) : ''
  const files = useMemo(() => {
    const bySegment = new Map(cached.map(file => [file.segment, file]))
    for (const file of newFiles) bySegment.set(file.segment, file)
    return bySegment
  }, [cached, newFiles])
  const { events, videoOffset } = useMemo(
    () => cloudTimeline([...files.values()], numbers[0], duration > 0 ? duration : Infinity),
    [files, numbers, duration],
  )
  const engaged = useMemo(() => cloudEngagement([...files.values()], duration > 0 ? duration : Infinity), [files, duration])
  const untried = numbers.filter(segment => !files.has(segment) && !missing.includes(segment))

  useEffect(() => {
    if (!active) {
      player.current?.pause()
      setPlaying(false)
    }
  }, [active])

  useEffect(() => {
    const element = player.current
    if (!element) return
    element.defaultPlaybackRate = rate
    element.playbackRate = rate
  }, [rate, url])

  useEffect(() => {
    if (!demo || !active || !playing || duration <= 0) return
    let previous = performance.now()
    const timer = setInterval(() => {
      const now = performance.now()
      const elapsed = (now - previous) * rate / 1000
      previous = now
      setTime(value => {
        const next = Math.min(duration, value + elapsed)
        if (next >= duration) setPlaying(false)
        return next
      })
    }, 125)
    return () => clearInterval(timer)
  }, [active, demo, duration, playing, rate])

  useEffect(() => {
    if (!active || !account || ticketAttempt.current === retry) return
    let cancelled = false
    setRequesting(true)
    setTicketError('')
    commaRoute(account.token, route.fullname).then(result => {
      if (cancelled) return
      setTicket(result)
      setMissing([])
      if (!result) setTicketError('This drive is no longer available in comma connect.')
    }).catch(cause => {
      if (cancelled) return
      setTicketError(cause instanceof CloudSessionExpired ? 'The comma session expired. Reconnect your account to play this drive.' :
        'Could not reach comma connect.')
    }).finally(() => {
      if (cancelled) return
      ticketAttempt.current = retry
      setRequesting(false)
    })
    return () => { cancelled = true }
  }, [account, active, retry, route.fullname])

  useEffect(() => {
    const element = player.current
    if (!element || !url) return
    let cancelled = false
    let hls: import('hls.js').default | undefined
    setVideoError(false)
    if (element.canPlayType('application/vnd.apple.mpegurl')) {
      element.src = url
    } else {
      import('hls.js').then(({ default: Hls }) => {
        if (cancelled) return
        if (!Hls.isSupported()) { setVideoError(true); return }
        hls = new Hls({ backBufferLength: 15, maxBufferLength: 24 })
        hls.on(Hls.Events.ERROR, (_, data) => {
          if (!data.fatal) return
          hls?.stopLoad()
          setVideoError(true)
        })
        hls.loadSource(url)
        hls.attachMedia(element)
      }).catch(() => { if (!cancelled) setVideoError(true) })
    }
    return () => {
      cancelled = true
      hls?.destroy()
      element.removeAttribute('src')
      element.load()
    }
  }, [url])

  useEffect(() => {
    if (!active || !account || !ticket || !ticket.url ||
        (eventAttempt.current?.ticket === ticket && eventAttempt.current.batch === batch)) return
    const slice = untried.slice(0, EVENT_BATCH)
    if (!slice.length) return
    let cancelled = false
    setLoadingEvents(true)
    commaRouteEvents(ticket, slice).then(result => {
      if (cancelled) return
      eventAttempt.current = { ticket, batch }
      setNewFiles(previous => [...previous, ...result.files])
      setMissing(previous => [...previous, ...result.unavailable])
      setLoadingEvents(false)
      if (result.files.length) saveEvents(account.scope, route.fullname, result.files)
    })
    return () => {
      cancelled = true
      setLoadingEvents(false)
    }
    // File updates are results of a batch. A new request starts on entry, a renewed ticket, or a user action.
  }, [account, active, batch, route.fullname, saveEvents, ticket])

  function seek(seconds: number) {
    setTime(seconds)
    const element = player.current
    if (element && element.readyState >= HTMLMediaElement.HAVE_METADATA) {
      element.currentTime = Math.max(0, Math.min(seconds - (videoOffset ?? 0), element.duration))
      wantedTime.current = null
    } else {
      wantedTime.current = seconds
    }
  }

  function togglePlayback() {
    if (demo) {
      if (!playing && time >= duration) setTime(0)
      setPlaying(!playing)
      return
    }
    const element = player.current
    if (!element || !url || videoError) return
    if (element.paused) void element.play().catch(() => setVideoError(true))
    else element.pause()
  }

  function retryPlayback() {
    if (player.current) wantedTime.current = time
    setTicket(null)
    setRetry(value => value + 1)
  }

  const counts = { alerts: events.filter(event => event.kind === 'alert').length,
    disengagements: events.filter(event => event.kind === 'disengagement').length,
    tags: events.filter(event => event.kind === 'tag').length }
  const engagedSeconds = engaged.reduce((total, span) => total + span.end - span.start, 0)
  const canPlay = demo ? duration > 0 : Boolean(url) && !videoError
  const coverage = numbers.length > 0 && !demo ? `Event data from ${files.size} of ${numbers.length} segments` +
    (missing.length > 0 ? ` · ${missing.length} unavailable` : '') : demo ? 'Sample events from the first segment' : ''
  const loadControls = !demo && ticket?.url && (untried.length > 0 || missing.length > 0) && <div className="button-row">
    {untried.length > 0 && <button className="secondary compact" type="button" disabled={loadingEvents}
      onClick={() => setBatch(value => value + 1)}>Load more segments</button>}
    {missing.length > 0 && <button className="text-button" type="button" disabled={loadingEvents}
      onClick={() => { setMissing([]); setBatch(value => value + 1) }}>Retry unavailable events</button>}
  </div>

  const header = <RouteDetailHeader back="Uploaded drives" onBack={onBack} title={date.format(recording.start_time_utc_millis)}
    subtitle={demo ? 'Sample upload' : 'Uploaded to comma connect'} stats={[
      ...(duration > 0 ? [['Duration', clock(duration)] as [string, string]] : []),
      ...(numbers.length > 0 ? [['Segments', numbers.length] as [string, number]] : []),
      ['Events', events.length],
    ]} />

  const stage = <RouteStage label={demo ? 'Sample camera still' : url && !videoError ? 'Road camera' : undefined}>
    {demo ? <img src={DEMO_STILL} alt="Synthetic road-camera still from a fictional highway" /> : <>
      {requesting && <StageMessage title="Checking uploaded footage" />}
      {!requesting && videoError && <StageMessage title="Uploaded road video could not play" tone="error">
        <button className="secondary compact" type="button" onClick={retryPlayback}>Retry cloud playback</button>
      </StageMessage>}
      {!requesting && !url && !videoError && <StageMessage title={ticketError ? 'Playback unavailable' : 'No streaming link'}>
        <p>{ticketError || (account ? 'No streaming link is available for this drive.' : 'Connect your comma account to play this drive.')}</p>
        {account && <button className="secondary compact" type="button" onClick={retryPlayback}>Retry cloud playback</button>}
      </StageMessage>}
    </>}
    {url && <video ref={player} hidden={videoError} playsInline preload="metadata" aria-label="Uploaded road camera"
      onClick={togglePlayback} onPlay={() => setPlaying(true)} onPause={() => setPlaying(false)}
      onError={() => setVideoError(true)} onLoadedMetadata={event => {
        event.currentTarget.playbackRate = rate
        if (wantedTime.current !== null) seek(wantedTime.current)
      }}
      onTimeUpdate={event => setTime(event.currentTarget.currentTime + (videoOffset ?? 0))} />}
  </RouteStage>

  const timeline = duration > 0 && <TimelinePanel>
    <TimeScrubber duration={duration} events={events} time={time} onSeek={seek} engaged={engaged} />
    <RouteTransport playing={playing} canPlay={canPlay} canSkip={canPlay} onToggle={togglePlayback}
      onSkip={offset => seek(Math.max(0, Math.min(duration, time + offset)))} rate={rate} onRate={setRate}
      subject={demo ? 'sample timeline' : 'uploaded video'} notice={loadingEvents ? 'Loading uploaded events…' : undefined} />
  </TimelinePanel>

  const tabs = <DetailTabs label="Upload analysis" options={DETAIL_TABS} value={tab} onChange={setTab}>
    {tab === 'overview' && <div className="rd-overview">
      <dl className="rd-facts">
        <div><dt>Engaged</dt><dd>{engaged.length ? clock(engagedSeconds) : '—'}</dd></div>
        <div><dt>Alerts</dt><dd>{counts.alerts}</dd></div>
        <div><dt>Disengagements</dt><dd>{counts.disengagements}</dd></div>
        <div><dt>Tags</dt><dd>{counts.tags}</dd></div>
      </dl>
      {coverage && <p className="rd-scope">{coverage}. Uploads carry events and engagement, not speed or GPS samples.</p>}
      {loadControls}
    </div>}
    {tab === 'events' && <EventList events={events} time={time} onSeek={seek} pageSize={24}
      empty={loadingEvents ? 'Loading uploaded events…' : 'No events in the loaded segments.'}>{loadControls}</EventList>}
  </DetailTabs>

  const actions = <RouteActions note={demo ? <p className="rd-note">Saving and comma connect links work with a connected account.</p> :
    account && <CloudDownload key={account.scope} token={account.token} route={recording} files={files} position={time} onDownloads={onDownloads} />}>
    {demo ? <button className="secondary compact" type="button" disabled>Open in comma connect</button> :
      <a className="rd-link-button" href={commaConnectRoute(route)} target="_blank" rel="noopener noreferrer">Open in comma connect</a>}
  </RouteActions>

  return <RouteDetailLayout header={header} player={stage} timeline={timeline} tabs={tabs} actions={actions} />
}

function countEvents(files: CloudSegmentEvents[]) {
  const { events } = cloudTimeline(files, undefined, Infinity)
  return { alerts: events.filter(event => event.kind === 'alert').length,
    disengagements: events.filter(event => event.kind === 'disengagement').length }
}

function cloudError(cause: unknown) {
  return cause instanceof CloudSessionExpired ? 'The comma session expired. Disconnect and reconnect the account.' :
    'Could not refresh uploads. Check your internet connection and try again.'
}

export function CloudRoutes({ active, demo, selectedRoute, onSelect, onDetailChange, onDownloads }: {
  active: boolean; demo: boolean; selectedRoute: string | null; onSelect: (route: string | null) => void
  onDetailChange: (open: boolean) => void; onDownloads: () => void
}) {
  const native = Capacitor.isNativePlatform()
  const [account, setAccount] = useState<CloudAccount | null>(null)
  const [library, setLibrary] = useState(emptyCloudLibrary)
  const [checked, setChecked] = useState(!native || demo)
  const [busy, setBusy] = useState(false)
  const [verified, setVerified] = useState<string | null>(null)
  const [loadingDevices, setLoadingDevices] = useState(false)
  const [page, setPage] = useState<{ device: string; next: number | null } | null>(null)
  const [loadingRoutes, setLoadingRoutes] = useState(false)
  const [deviceError, setDeviceError] = useState('')
  const [routeError, setRouteError] = useState('')
  const [retry, setRetry] = useState(0)
  const scope = useRef<string | null>(null)
  const olderRequest = useRef<AbortController | null>(null)
  const device = library.device
  const routes = demo ? DEMO_ROUTES : library.routes.filter(route => route.fullname.startsWith(device + '|'))
  const selected = routes.find(route => route.fullname === selectedRoute)
  const inDetail = selected !== undefined
  const anchor = useRef<HTMLDivElement>(null)
  const rememberScroll = useScrollMemory(anchor, inDetail, active)
  const verification = account ? `${account.scope}:${retry}` : null
  const authReady = verification !== null && verification === verified

  useEffect(() => {
    onDetailChange(inDetail)
    return () => onDetailChange(false)
  }, [inDetail, onDetailChange])

  useEffect(() => {
    if (!native || demo) return
    let cancelled = false
    SecureStorage.get(KEY, false, false).then(async value => {
      const session = cloudAccount(value)
      if (cancelled || !session) return
      if (typeof value === 'string') await SecureStorage.set(KEY, session, false, false, KeychainAccess.whenUnlockedThisDeviceOnly)
      if (cancelled) return
      setLibrary(readCloudLibrary(session.scope))
      scope.current = session.scope
      setAccount(session)
    }).catch(() => { if (!cancelled) setDeviceError('Could not open this phone’s saved cloud session.') })
      .finally(() => { if (!cancelled) setChecked(true) })
    return () => { cancelled = true }
  }, [demo, native])

  useEffect(() => {
    if (account && scope.current === account.scope) saveCloudLibrary(account.scope, library)
  }, [account, library])

  const saveEvents = useCallback((owner: string, name: string, files: CloudSegmentEvents[]) => {
    if (scope.current !== owner) return
    setLibrary(previous => ({ ...previous, events: retainCloudEvents(previous, name, files) }))
  }, [])

  useEffect(() => {
    if (!active || !account || authReady) return
    let cancelled = false
    setLoadingDevices(true)
    setDeviceError('')
    commaDevices(account.token).then(devices => {
      if (cancelled || scope.current !== account.scope) return
      const ids = new Set(devices.map(item => item.dongle_id))
      setLibrary(previous => ({
        ...previous,
        devices,
        device: ids.has(previous.device) ? previous.device : devices[0]?.dongle_id ?? '',
        routes: previous.routes.filter(route => ids.has(route.fullname.split('|')[0])),
        events: previous.events.filter(([name]) => ids.has(name.split('|')[0])),
      }))
      setVerified(verification)
    }).catch(cause => { if (!cancelled) setDeviceError(cloudError(cause)) })
      .finally(() => { if (!cancelled) setLoadingDevices(false) })
    return () => {
      cancelled = true
      setLoadingDevices(false)
    }
  }, [account, active, authReady, verification])

  useEffect(() => {
    if (!active || !account || !authReady || !device) return
    let cancelled = false
    setLoadingRoutes(true)
    setRouteError('')
    setPage(null)
    commaRoutes(account.token, device, Date.now()).then(result => {
      if (cancelled || scope.current !== account.scope) return
      setLibrary(previous => ({ ...previous, routes: mergeCloudRoutes(previous, result.routes), checkedAt: Date.now() }))
      setPage({ device, next: result.next })
    }).catch(cause => { if (!cancelled) setRouteError(cloudError(cause)) })
      .finally(() => { if (!cancelled) setLoadingRoutes(false) })
    return () => {
      cancelled = true
      setLoadingRoutes(false)
      olderRequest.current?.abort()
      olderRequest.current = null
    }
  }, [account, active, authReady, device])

  async function signOut() {
    setBusy(true)
    setDeviceError('')
    try {
      await SecureStorage.remove(KEY, false)
      scope.current = null
      olderRequest.current?.abort()
      clearCloudLibrary()
      setAccount(null)
      setLibrary(emptyCloudLibrary)
      setPage(null)
      setVerified(null)
      setRouteError('')
      onSelect(null)
    } catch {
      setDeviceError('Could not remove the saved session.')
    } finally {
      setBusy(false)
    }
  }

  async function connect(event: FormEvent<HTMLFormElement>) {
    event.preventDefault()
    const form = event.currentTarget
    const value = new FormData(form).get('token')
    form.reset()
    const session = cloudAccount(typeof value === 'string' ? value.trim() : '')
    if (!session) {
      setDeviceError('Enter a comma API token.')
      return
    }
    setBusy(true)
    setDeviceError('')
    try {
      const devices = await commaDevices(session.token)
      await SecureStorage.set(KEY, session, false, false, KeychainAccess.whenUnlockedThisDeviceOnly)
      clearCloudLibrary()
      scope.current = session.scope
      setLibrary({ ...emptyCloudLibrary, devices, device: devices[0]?.dongle_id ?? '' })
      setVerified(`${session.scope}:${retry}`)
      setAccount(session)
    } catch (cause) {
      setDeviceError(cause instanceof CloudSessionExpired ? 'Comma rejected that token.' :
        'Could not connect this account. Check your internet connection and try again.')
    } finally {
      setBusy(false)
    }
  }

  async function older() {
    if (!account || !page || page.device !== device || page.next === null || loadingRoutes) return
    const request = new AbortController()
    olderRequest.current = request
    setLoadingRoutes(true)
    setRouteError('')
    const known = new Set(routes.map(route => route.fullname))
    let cursor: number | null = page.next
    try {
      // A cached library can already contain several pages fetched by a prior app session.
      while (cursor !== null) {
        request.signal.throwIfAborted()
        const result = await commaRoutes(account.token, device, cursor)
        request.signal.throwIfAborted()
        const { next } = result
        if (next !== null && next >= cursor) throw new Error('The comma cloud returned the same page.')
        const hasNew = result.routes.some(route => !known.has(route.fullname))
        cursor = next
        if (hasNew || cursor === null) {
          setLibrary(previous => ({ ...previous, routes: mergeCloudRoutes(previous, result.routes), checkedAt: Date.now() }))
          break
        }
      }
      setPage({ device, next: cursor })
    } catch (cause) {
      if (!request.signal.aborted) setRouteError(cloudError(cause))
    } finally {
      if (olderRequest.current === request) {
        olderRequest.current = null
        setLoadingRoutes(false)
      }
    }
  }

  const error = deviceError || routeError
  const refreshing = loadingDevices || loadingRoutes
  const groups = groupByDay(routes, route => route.start_time_utc_millis)
  const eventCounts = new Map(library.events.map(([name, files]) => [name, countEvents(files)] as const))
  const renderRoute = (route: CloudRouteMetadata) => {
    const count = route.segment_numbers?.length ?? 0
    const seconds = (route.end_time_utc_millis - route.start_time_utc_millis) / 1000
    const counts = demo ? countEvents(DEMO_FILES) : eventCounts.get(route.fullname)
    const badges: RouteBadge[] = [
      ...(counts?.alerts ? [{ label: plural(counts.alerts, 'alert'), tone: 'gold' as const }] : []),
      ...(counts?.disengagements ? [{ label: plural(counts.disengagements, 'disengagement'), tone: 'rose' as const }] : []),
      ...(counts ? [{ label: 'Events saved', tone: 'accent' as const, title: 'Event data is kept on this phone for offline browsing.' }] : []),
    ]
    return <RouteCard title={timeRange(route.start_time_utc_millis, seconds > 0 ? route.end_time_utc_millis : undefined)}
      subtitle="Uploaded to comma connect" facts={[seconds > 0 ? durationLabel(seconds) : '', count ? plural(count, 'segment') : '']
        .filter(Boolean)} badges={badges} onOpen={() => { rememberScroll(); onSelect(route.fullname) }}
      thumbnail={<ThumbnailPlaceholder kind="cloud" label="Uploaded" />} />
  }

  return <div ref={anchor} className="rt-source">
    {selected ? <CloudDrive key={selected.fullname} route={selected} account={account} demo={demo} active={active}
      cached={demo ? DEMO_FILES : library.events.find(([name]) => name === selected.fullname)?.[1] ?? EMPTY_FILES}
      saveEvents={saveEvents} onBack={() => onSelect(null)} onDownloads={onDownloads} /> :
    <section className="rt-list" aria-label="Drives uploaded to comma connect">
      <RouteListHeader title="comma connect"
        action={account && <button type="button" className="text-button" disabled={busy || refreshing}
          onClick={() => setRetry(value => value + 1)}>{refreshing ? 'Refreshing…' : 'Refresh'}</button>}
        stats={routes.length ? [['Drives', routes.length], ['Segments', routes.reduce((total, route) =>
          total + (route.segment_numbers?.length ?? 0), 0)], ['Events saved', demo ? 1 : library.events.length]] : undefined}>
        {library.devices && library.devices.length > 1 && <label className="field">Cloud device
          <select value={device} disabled={busy}
            onChange={event => { const id = event.target.value; setLibrary(previous => ({ ...previous, device: id })); setPage(null) }}>
            {library.devices.map((item, index) => <option key={item.dongle_id} value={item.dongle_id}>{item.alias || `Device ${index + 1}`}</option>)}
          </select>
        </label>}
      </RouteListHeader>
      {!checked && <RouteListLoading label="Opening cloud library" />}
      {checked && !demo && !account && <ScreenMessage title="Connect comma connect">
        <p>Browse drives retained in your comma account over the phone’s internet connection.</p>
        <a href="https://connect.comma.ai/" target="_blank" rel="noopener noreferrer">Sign in at comma connect</a>
        {native ? <details className="rt-token">
          <summary>Connect with a comma API token</summary>
          <p>Use the token from a comma developer session. Companion stores it securely on this phone.</p>
          <a href="https://api.comma.ai/#authentication" target="_blank" rel="noopener noreferrer">Comma API sign-in instructions</a>
          <form onSubmit={event => void connect(event)}>
            <label className="field">Comma API token
              <input name="token" type="password" autoComplete="off" autoCapitalize="none" spellCheck={false} required />
            </label>
            <button className="compact" disabled={busy}>{busy ? 'Connecting…' : 'Connect account'}</button>
          </form>
        </details> : <p>Open the installed iOS or Android app to connect an account.</p>}
      </ScreenMessage>}
      {account && error && routes.length > 0 && library.checkedAt && <p className="rt-notice">
        Showing saved drives · Last refreshed {date.format(library.checkedAt)}
      </p>}
      {groups.length > 0 && <RouteDayList groups={groups} label="Uploaded drives by day" render={renderRoute}
        itemKey={route => route.fullname} />}
      {account && refreshing && !routes.length && <RouteListLoading label="Refreshing uploaded drives" />}
      {account && !refreshing && authReady && library.devices?.length === 0 &&
        <RouteListEmpty title="No linked devices"><p>No devices are linked to this comma account.</p></RouteListEmpty>}
      {account && !refreshing && !error && page?.device === device && !routes.length &&
        <RouteListEmpty title="No uploaded drives"><p>Drives appear here after the comma uploads them.</p></RouteListEmpty>}
      {error && <RouteListError message={error} onRetry={account ? () => setRetry(value => value + 1) : undefined} />}
      {page && page.device === device && page.next !== null && <button type="button" className="secondary"
        disabled={busy || refreshing} onClick={() => void older()}>{loadingRoutes ? 'Loading older drives…' : 'Load older drives'}</button>}
      {account && <button type="button" className="text-button rt-signout" disabled={busy} onClick={() => void signOut()}>
        Disconnect account</button>}
    </section>}
  </div>
}
