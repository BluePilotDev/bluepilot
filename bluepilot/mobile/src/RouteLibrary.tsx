import { memo, useCallback, useDeferredValue, useEffect, useMemo, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { CAMERA_NAMES, CAMERAS, ROUTE_STORAGE_LABELS } from './companionApi'
import type { Camera, CatalogRoute, Route, RouteFilter } from './companionApi'
import { demoRecentDrives } from './demoRoutes'
import { RecordedRoute } from './RecordedRoute'
import { readRecentDrives, readRouteThumbnails, removeCachedRecording, ROUTE_THUMBNAIL_LIMIT, saveRecentDrive, saveRouteThumbnail } from './recentDrives'
import type { RecentDrive } from './recentDrives'
import { filterLocalRoutes, findCatalogRoute, routeNameBatches } from './routeCatalog'
import { DriveRouteCard, RouteCard, RouteDayList, RouteListEmpty, RouteListError, RouteListHeader, RouteListLoading, ThumbnailPlaceholder } from './RouteCards'
import type { RouteBadge } from './RouteCards'
import { durationLabel, groupByDay, parseTime, plural, timeRange } from './routeFormat'
import { recentDriveSummary } from './routeMetrics'
import { ScreenMessage, Segments } from './ScreenUI'
import { useTransfers } from './TransferCenter'
import { useScrollMemory } from './useScrollMemory'
import './styles/routes.css'
const demoRoad = new URL('./assets/demo-road.jpg', import.meta.url).href

const dateFormat = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
const labelDate = (route: Route) => parseTime(route.timestamp)
const labelTitle = (route: Route) => {
  const time = labelDate(route)
  return time === null ? route.baseName : dateFormat.format(time)
}
type ListedRoute = { route: CatalogRoute; time: number | null; summary?: ReturnType<typeof recentDriveSummary> }
type CatalogRefresh = { owner: CompanionConnection }
type Catalog = {
  owner: CompanionConnection; routes: CatalogRoute[]; offset: number | null; total: number | null; filter: string
  refresh: CatalogRefresh | null
}
type ResolvedRoute = { owner: CompanionConnection; name: string } &
  ({ route: CatalogRoute | null; failed: false } | { failed: true })
const LIST_BATCH = 36
type LoadThumbnail = (connection: CompanionConnection, route: CatalogRoute, signal: AbortSignal) => Promise<string | null>

function readBookmarks(key: string) {
  try {
    const data: unknown = JSON.parse(localStorage.getItem(key) ?? '[]')
    if (Array.isArray(data)) return data.filter((item): item is string => typeof item === 'string')
  } catch {
    // Browsing also works without persistent bookmark storage.
  }
  return []
}

async function readLegacyCatalog(connection: CompanionConnection, offset: number, maxPages: number, signal: AbortSignal) {
  const routes: CatalogRoute[] = []
  let next: number | null = offset
  for (let page = 0; page < maxPages && next !== null && !signal.aborted; page++) {
    const start: number = next
    const result = await connection.getRoutes(start)
    routes.push(...result.routes)
    next = result.nextOffset !== null && result.nextOffset > start ? result.nextOffset : null
  }
  return { routes, offset: next, total: null }
}

function chronological(routes: CatalogRoute[]) {
  return routes.sort((a, b) => b.timestamp.localeCompare(a.timestamp) || b.baseName.localeCompare(a.baseName))
}

async function readCatalog(connection: CompanionConnection, filter: RouteFilter, offset: number, maxPages: number, signal: AbortSignal) {
  const routes: CatalogRoute[] = []
  const batches = filter.names ? routeNameBatches(filter.names) : null
  if (batches && !batches.length) return { routes, offset: null, total: 0 }
  let next: number | null = offset
  let total = 0
  for (const names of batches ?? [undefined]) {
    const requested = { ...filter, names }
    if (batches) next = 0
    for (let page = 0; next !== null && (batches || page < maxPages); page++) {
      signal.throwIfAborted()
      const result = await connection.getRouteSearch(requested, next, signal)
      if (!result) return readLegacyCatalog(connection, offset, maxPages, signal)
      signal.throwIfAborted()
      routes.push(...result.routes)
      next = result.nextOffset
      total = result.total
    }
  }
  if (batches) {
    chronological(routes)
    if (filter.oldest) routes.reverse()
    return { routes, offset: null, total: routes.length }
  }
  return { routes, offset: next, total }
}

function RouteThumbnail({ route, connection, demo, load, saved }: {
  route: CatalogRoute; connection: CompanionConnection | null; demo: boolean; load: LoadThumbnail; saved?: string
}) {
  const element = useRef<HTMLSpanElement>(null)
  const [preview, setPreview] = useState<{ owner: CompanionConnection; image: string | null }>()

  useEffect(() => {
    const target = element.current
    if (!target || demo || !connection || !route.thumbnailSupported || saved) return
    let request: AbortController | null = null
    const observer = new IntersectionObserver(([entry]) => {
      if (!entry.isIntersecting) {
        request?.abort()
        request = null
        return
      }
      if (request) return
      const pending = request = new AbortController()
      void load(connection, route, pending.signal).then(image => {
        if (pending.signal.aborted) return
        setPreview({ owner: connection, image })
        observer.disconnect()
      }).catch(() => {
        if (!pending.signal.aborted) setPreview({ owner: connection, image: null })
      }).finally(() => {
        if (request === pending) request = null
      })
    })
    observer.observe(target)
    return () => {
      observer.disconnect()
      request?.abort()
    }
  }, [connection, demo, load, route, saved])

  const image = demo ? demoRoad : saved ?? preview?.image
  const hasRoad = route.cameras.some(camera => camera !== 'driver')
  const fallback = !hasRoad ? 'Logs only' : !route.thumbnailSupported || !connection || preview?.owner === connection ? 'No preview' : ''
  return <span ref={element} className="rt-thumb">
    {image ? <img src={image} alt="" loading="lazy" decoding="async"
                  className={demo ? `rt-thumb-sample rt-sample-${route.catalogIndex % 3}` : undefined} /> :
      <ThumbnailPlaceholder kind={hasRoad ? 'road' : 'log'} label={fallback || undefined} />}
  </span>
}

function cameraSummary(route: CatalogRoute) {
  return route.cameras.filter(item => item !== 'lq' || !route.cameras.includes('front')).map(item => CAMERA_NAMES[item]).join(' · ') ||
    'Telemetry only'
}

const DriveCard = memo(function DriveCard({ record, bookmarked, onOpen, locked, connection, demo, loadThumbnail, savedImage }: {
  record: ListedRoute; bookmarked: boolean; onOpen: (route: CatalogRoute) => void; locked: boolean
  connection: CompanionConnection | null; demo: boolean; loadThumbnail: LoadThumbnail; savedImage?: string
}) {
  const { route, time, summary } = record
  const places = summary?.start || summary?.end ?
    [summary.start, summary.end !== summary.start ? summary.end : undefined].filter(Boolean).join(' → ') : ''
  const facts = [
    summary?.duration ? durationLabel(summary.duration) : `≈ ${durationLabel(route.segments * 60)}`,
    summary?.distance, plural(route.segments, 'segment'),
  ].filter((fact): fact is string => Boolean(fact))
  const title = time === null ? route.baseName : timeRange(time, summary?.duration ? time + summary.duration * 1000 : undefined)
  const thumbnail = <RouteThumbnail route={route} connection={connection} demo={demo} load={loadThumbnail} saved={savedImage} />
  if (summary?.distance || summary?.engaged != null) {
    const stats = ([[summary.distance, 'distance'], [summary.avgSpeed, 'avg'], [summary.topSpeed, 'top']] as [string | undefined, string][])
      .flatMap(([value, label]) => value ? [[value, label] as [string, string]] : [])
    const foot = [
      ...(summary.alerts != null ? [{ label: plural(summary.alerts, 'alert'), warn: summary.alerts > 2 }] : []),
      { label: plural(route.segments, 'segment') },
      ...(summary.keepLonger ? [{ label: 'Keep longer' }] : []),
      ...(route.storage ? [{ label: route.storage === 'external' ? 'External' : 'Internal + external' }] : []),
    ]
    return <DriveRouteCard title={title} subtitle={places || cameraSummary(route)} thumbnail={thumbnail}
      duration={summary.duration ? durationLabel(summary.duration) : undefined} stats={stats} engaged={summary.engaged ?? undefined}
      pinned={bookmarked ? 'Bookmarked' : undefined} foot={foot} disabled={locked} onOpen={() => onOpen(route)} />
  }
  const badges: RouteBadge[] = [
    ...(summary?.alerts ? [{ label: plural(summary.alerts, 'alert'), tone: 'gold' as const }] : []),
    ...(bookmarked ? [{ label: 'Bookmarked', tone: 'accent' as const }] : []),
    ...(summary?.keepLonger ? [{ label: 'Keep longer', tone: 'periwinkle' as const }] : []),
    ...(route.storage ? [{ label: route.storage === 'external' ? 'External' : 'Internal + external',
      title: ROUTE_STORAGE_LABELS[route.storage] }] : []),
  ]
  return <RouteCard title={title} subtitle={places || cameraSummary(route)} facts={facts} badges={badges} disabled={locked}
    onOpen={() => onOpen(route)} thumbnail={thumbnail} />
})

export function RoutesPanel({ connection, identity, demo, active, selection, onSelect, onDetailChange, managing, onManage, onDownloads }: {
  connection: CompanionConnection | null; identity: string; demo: boolean; active: boolean
  selection: CatalogRoute | null; onSelect: (route: CatalogRoute | null) => void; onDetailChange: (open: boolean) => void
  managing: boolean; onManage: (value: boolean) => void; onDownloads?: () => void
}) {
  const { transfers } = useTransfers()
  const transferring = transfers.some(item => item.demo === demo && item.state === 'running')
  const bookmarkKey = `companion-bookmarks:${identity}`
  const [bookmarks, setBookmarks] = useState(() => new Set(demo ? ['demo-morning'] : readBookmarks(bookmarkKey)))
  const [catalog, setCatalog] = useState<Catalog | null>(null)
  const [known, setKnown] = useState(new Map<string, CatalogRoute>())
  const [resolved, setResolved] = useState<ResolvedRoute | null>(null)
  const selected = selection
  const requestRef = useRef<AbortController | null>(null)
  const anchor = useRef<HTMLDivElement>(null)
  const thumbnails = useRef(new Map<string, string>()).current
  const removed = useRef(new Set<string>()).current
  const thumbnailQueue = useRef<Promise<unknown>>(Promise.resolve())
  const [savedThumbnails, setSavedThumbnails] = useState<Map<string, string> | null>(null)
  const [recent, setRecent] = useState<RecentDrive[]>([])
  const [readingRecent, setReadingRecent] = useState(!demo)
  const [working, setWorking] = useState(false)
  const [error, setError] = useState('')
  const [notice, setNotice] = useState('')
  const [retry, setRetry] = useState(0)
  const [refresh, setRefresh] = useState<CatalogRefresh | null>(null)
  const scanned = useRef<CatalogRefresh | null>(null)
  const [query, setQuery] = useState('')
  const deferredQuery = useDeferredValue(query)
  const [camera, setCamera] = useState<Camera | 'all'>('all')
  const [collection, setCollection] = useState<'all' | 'bookmarks'>('all')
  const [limit, setLimit] = useState(LIST_BATCH)
  const [newestFirst, setNewestFirst] = useState(true)

  useEffect(() => {
    if (!demo || !connection) return
    const request = new AbortController()
    void demoRecentDrives(connection, request.signal).then(drives => {
      if (!request.signal.aborted) setRecent(previous => previous.length ? previous : drives)
    }).catch(() => {})
    return () => request.abort()
  }, [connection, demo])

  useEffect(() => {
    if (demo) return
    let cancelled = false
    void readRecentDrives(identity).then(drives => {
      if (cancelled) return
      setRecent(drives.filter(drive => !removed.has(drive.route.baseName)))
      setReadingRecent(false)
    })
    void readRouteThumbnails(identity).then(images => {
      if (!cancelled) setSavedThumbnails(new Map([...images].filter(([name]) => !removed.has(name))))
    })
    return () => { cancelled = true }
  }, [demo, identity, removed])

  const loadThumbnail = useCallback<LoadThumbnail>((source, route, signal) => {
    // Submit only one thumbnail at a time so an entire viewport cannot queue ahead of a drive tap.
    const result = thumbnailQueue.current.catch(() => {}).then(async () => {
      signal.throwIfAborted()
      const name = route.baseName
      const cached = thumbnails.get(name)
      if (cached) return cached
      const image = await source.getRouteThumbnail(route, signal)
      signal.throwIfAborted()
      if (image && !removed.has(name)) {
        thumbnails.set(name, image)
        if (thumbnails.size > ROUTE_THUMBNAIL_LIMIT) {
          const oldest = thumbnails.keys().next().value
          if (oldest !== undefined) thumbnails.delete(oldest)
        }
        void saveRouteThumbnail(identity, name, image)
      }
      return image
    })
    thumbnailQueue.current = result
    return result
  }, [identity, removed, thumbnails])

  const retainDrive = useCallback((drive: RecentDrive) => {
    if (removed.has(drive.route.baseName)) return
    if (demo) {
      setRecent(previous => [drive, ...previous.filter(item => item.route.baseName !== drive.route.baseName)])
      return
    }
    const thumbnail = thumbnails.get(drive.route.baseName) ?? drive.thumbnail
    void saveRecentDrive(identity, { ...drive, thumbnail }).then(saved => {
      if (saved) setRecent(saved.filter(item => !removed.has(item.route.baseName)))
    })
  }, [demo, identity, removed, thumbnails])

  const filter = useMemo<RouteFilter>(() => ({
    text: deferredQuery.trim() || undefined,
    camera: camera === 'all' ? undefined : camera,
    oldest: !newestFirst || undefined,
    names: collection === 'bookmarks' ? [...bookmarks] : undefined,
  }), [bookmarks, camera, collection, deferredQuery, newestFirst])
  const filterKey = JSON.stringify(filter)
  const current = catalog?.filter === filterKey || catalog?.total === null ? catalog : null
  const requestedRefresh = refresh?.owner === connection ? refresh : null
  const synced = Boolean(connection && current?.owner === connection && current.refresh === requestedRefresh)
  const fetching = Boolean(connection && working && !selected)
  const selectedName = selected?.baseName
  const selectedInCatalog = catalog?.owner === connection ? catalog?.routes.find(route => route.baseName === selectedName) : undefined
  const selectedLookup = resolved?.owner === connection && resolved.name === selectedName ? resolved : null
  const registered = selectedInCatalog ?? (selectedLookup?.failed === false ? selectedLookup.route : null)

  function remember(routes: CatalogRoute[]) {
    setKnown(previous => {
      const updated = new Map(previous)
      for (const route of routes) if (!removed.has(route.baseName)) updated.set(route.baseName, route)
      return updated
    })
  }

  useEffect(() => {
    onDetailChange(selectedName !== undefined)
    return () => onDetailChange(false)
  }, [selectedName, onDetailChange])

  useEffect(() => {
    if (!connection || !active || selectedName || synced || transferring) return
    const request = new AbortController()
    requestRef.current = request
    setError('')
    setWorking(true)
    async function readPage(source: CompanionConnection) {
      try {
        if (requestedRefresh && scanned.current !== requestedRefresh) {
          await source.refreshRoutes?.(request.signal)
          scanned.current = requestedRefresh
        }
        const result = await readCatalog(source, filter, 0, 1, request.signal)
        if (request.signal.aborted) return
        remember(result.routes)
        setCatalog({ ...result, owner: source, filter: filterKey, refresh: requestedRefresh })
      } catch {
        if (!request.signal.aborted) setError(requestedRefresh ?
          'Could not refresh drives over Bluetooth. Loaded drives are still available.' : 'Could not load drives over Bluetooth.')
      } finally {
        if (requestRef.current === request) {
          requestRef.current = null
          setWorking(false)
        }
      }
    }
    const timer = setTimeout(() => void readPage(connection), filter.text ? 220 : 0)
    return () => {
      clearTimeout(timer)
      request.abort()
    }
  }, [active, connection, filter, filterKey, requestedRefresh, retry, selectedName, synced, transferring])

  useEffect(() => {
    return () => {
      if (requestRef.current) {
        requestRef.current.abort()
        requestRef.current = null
        setWorking(false)
      }
    }
  }, [active, connection, filterKey, selectedName, transferring])

  useEffect(() => {
    if (!connection || !active || !selectedName || selectedInCatalog || selectedLookup || transferring) return
    const request = new AbortController()
    void findCatalogRoute(connection, selectedName, request.signal).then(route => {
      if (!request.signal.aborted) {
        if (route) remember([route])
        setResolved({ owner: connection, name: selectedName, route, failed: false })
      }
    }).catch(() => {
      if (!request.signal.aborted) setResolved({ owner: connection, name: selectedName, failed: true })
    })
    return () => request.abort()
  }, [active, connection, selectedInCatalog, selectedLookup, selectedName, transferring])

  async function loadMore() {
    if (!connection || !synced || current?.offset == null || requestRef.current) return
    const request = new AbortController()
    requestRef.current = request
    setError('')
    setWorking(true)
    try {
      const page = await readCatalog(connection, filter, current.offset, 5, request.signal)
      if (!request.signal.aborted) {
        remember(page.routes)
        setCatalog(previous => previous === current ?
          { ...page, owner: connection, filter: filterKey, refresh: current.refresh, routes: [...current.routes, ...page.routes] } : previous)
        setLimit(value => value + LIST_BATCH)
      }
    } catch {
      if (!request.signal.aborted) setError('Could not load more drives. Your loaded drives are still available.')
    } finally {
      if (requestRef.current === request) {
        requestRef.current = null
        setWorking(false)
      }
    }
  }

  function toggleBookmark(name: string) {
    const updated = new Set(bookmarks)
    if (updated.has(name)) updated.delete(name)
    else updated.add(name)
    setBookmarks(updated)
    if (demo) return
    try {
      localStorage.setItem(bookmarkKey, JSON.stringify([...updated]))
    } catch {
      // Keep the bookmark in memory when persistent storage is unavailable.
    }
  }

  const records = useMemo(() => {
    const merged = new Map(recent.map(drive => [drive.route.baseName, drive.route]))
    for (const [name, route] of known) merged.set(name, route)
    return chronological([...merged.values()])
  }, [known, recent])
  const savedImages = useMemo(() => new Map([
    ...savedThumbnails ?? [],
    ...recent.flatMap(drive => drive.thumbnail ? [[drive.route.baseName, drive.thumbnail] as const] : []),
  ]), [recent, savedThumbnails])
  const remote = connection ? current : null
  const summaries = useMemo(() => new Map(recent.map(drive => [drive.route.baseName, {
    segments: drive.route.segments, summary: recentDriveSummary(drive),
  }])), [recent])
  const visible = useMemo(() => {
    const routes = remote?.total != null ? remote.routes : filterLocalRoutes(records, filter)
    return routes.filter(route => !removed.has(route.baseName)).map(route => {
      const saved = summaries.get(route.baseName)
      return { route, time: labelDate(route), summary: saved?.segments === route.segments ? saved.summary : undefined }
    })
  }, [remote, filter, records, removed, summaries])
  const sections = useMemo(() => groupByDay(visible.slice(0, limit), record => record.time), [visible, limit])

  function closeDrive() {
    onSelect(null)
  }

  function removeDriveFromList(name: string) {
    removed.add(name)
    thumbnails.delete(name)
    setSavedThumbnails(previous => previous && new Map([...previous].filter(([key]) => key !== name)))
    setRecent(previous => previous.filter(item => item.route.baseName !== name))
    setKnown(previous => new Map([...previous].filter(([key]) => key !== name)))
    setCatalog(previous => previous && { ...previous, routes: previous.routes.filter(item => item.baseName !== name) })
    setResolved(null)
    if (bookmarks.has(name)) toggleBookmark(name)
    if (connection) setRefresh({ owner: connection })
    void removeCachedRecording(identity, name)
    setNotice('Recording removed from comma.')
    closeDrive()
  }

  const detailOpen = selectedName !== undefined
  const rememberScroll = useScrollMemory(anchor, detailOpen, active)
  const openDrive = useMemo(() => (route: CatalogRoute) => {
    setNotice('')
    rememberScroll()
    onSelect(route)
  }, [onSelect, rememberScroll])

  const locked = transferring || Boolean(fetching && requestedRefresh)
  const thumbnailSource = active && synced && !fetching && !transferring && savedThumbnails !== null ? connection : null
  const renderDrive = (record: ListedRoute) => <DriveCard record={record} bookmarked={bookmarks.has(record.route.baseName)}
    onOpen={openDrive} locked={locked} connection={thumbnailSource} demo={demo} loadThumbnail={loadThumbnail}
    savedImage={savedImages.get(record.route.baseName)} />

  if (selected) {
    const lookup = selectedLookup ? (selectedLookup.failed ? 'failed' : 'missing') : (transferring ? 'waiting' : 'searching')
    return <div ref={anchor} className="rt-source">
      <RecordedRoute key={selected.baseName} connection={registered ? connection : null}
        identity={identity} route={registered ?? selected} title={labelTitle(selected)} demo={demo} active={active}
        savedDrive={recent.find(drive => drive.route.baseName === selected.baseName)} onCacheDrive={retainDrive}
        lookup={connection && !registered ? lookup : undefined} onRetryLookup={() => setResolved(null)}
        bookmarked={bookmarks.has(selected.baseName)} onBookmark={() => toggleBookmark(selected.baseName)}
        onBack={closeDrive} managing={managing} onManage={onManage} onDownloads={onDownloads}
        onRemoved={transferring ? undefined : () => removeDriveFromList(selected.baseName)} />
    </div>
  }

  const filtered = Boolean(filter.text || filter.camera || filter.names)
  const totalClips = visible.reduce((total, record) => total + record.route.segments, 0)
  const bookmarked = visible.filter(record => bookmarks.has(record.route.baseName)).length
  const emptyTitle = filtered ? (synced && current?.total != null ? 'No drives match these filters' : 'No loaded drives match these filters') :
    connection ? 'No recordings on this comma' : 'Connect to load recordings'
  return <div ref={anchor} className="rt-source">
    <section className="rt-list" aria-label="Recordings on the comma">
      <RouteListHeader title="On your comma"
        action={connection?.refreshRoutes && <button className="text-button" type="button" disabled={fetching || transferring}
          onClick={() => setRefresh({ owner: connection })}>{fetching && requestedRefresh ? 'Refreshing…' : 'Refresh'}</button>}
        stats={visible.length > 0 ? [
          [remote?.total != null ? filtered ? 'Matching' : 'Drives' : 'Loaded', remote?.total ?? visible.length],
          [remote?.offset != null ? 'Segments loaded' : 'Segments', totalClips],
          ['Bookmarked', bookmarked],
        ] : undefined} />
      {notice && <p className="rt-notice" role="status">{notice}</p>}
      {!connection && records.length > 0 && <ScreenMessage title="Offline drive list">
        <p>Recently opened drives and loaded logs are available. Saved videos are in Downloads.</p>
      </ScreenMessage>}
      <div className="rt-filters">
        <label className="field rt-search">Search drives<input type="search" value={query} maxLength={128}
          onChange={event => { setQuery(event.target.value); setLimit(LIST_BATCH) }} placeholder="Date or route name" /></label>
        <label className="field">Camera<select value={camera} onChange={event => { setCamera(event.target.value as typeof camera); setLimit(LIST_BATCH) }}>
          <option value="all">All cameras</option>
          {CAMERAS.map(item => <option key={item} value={item}>{CAMERA_NAMES[item]}</option>)}
        </select></label>
        <label className="field">Order<select value={newestFirst ? 'newest' : 'oldest'}
          onChange={event => { setNewestFirst(event.target.value === 'newest'); setLimit(LIST_BATCH) }}>
          <option value="newest">Newest first</option><option value="oldest">Oldest first</option>
        </select></label>
        <Segments label="Drive collection" options={[['all', 'All drives'], ['bookmarks', 'Bookmarked']]}
          value={collection} onChange={value => { setCollection(value); setLimit(LIST_BATCH) }} />
      </div>
      {fetching && !synced && visible.length > 0 && <p className="rt-notice" role="status">Checking the comma’s catalog…</p>}
      {transferring && <p className="rt-notice" role="status">A clip is downloading. The list unlocks when it finishes.</p>}
      {sections.length > 0 && <RouteDayList groups={sections} label="Drives by day" render={renderDrive}
        itemKey={record => record.route.baseName} />}
      {(fetching || (!connection && readingRecent)) && !visible.length && <RouteListLoading
        label={readingRecent && !connection ? 'Reading recent drives' : 'Loading drives'} />}
      {!fetching && !error && !visible.length && !readingRecent && <RouteListEmpty title={emptyTitle}>
        <p>{filtered ? 'Clear the search or choose another camera.' : connection ?
          'Drives appear here after the comma records them.' : 'Open Device to connect to your comma over Bluetooth.'}</p>
      </RouteListEmpty>}
      {visible.length > limit && <button className="secondary" type="button"
        onClick={() => setLimit(value => value + LIST_BATCH)}>Show more loaded drives</button>}
      {current?.offset != null && synced && <button className="secondary" type="button" disabled={fetching}
        onClick={() => void loadMore()}>{fetching ? 'Loading more drives…' : 'Load more from comma'}</button>}
      {error && <RouteListError message={error} onRetry={!synced && connection && !fetching ? () => setRetry(value => value + 1) : undefined} />}
    </section>
  </div>
}
