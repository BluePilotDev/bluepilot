import { useEffect, useMemo, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import { ConfirmAction, ScreenMessage, displayBytes } from './ScreenUI'
import { ALL_STATES, UNITED_STATES, canChangeMaps, loadRegions, mapsPhase, regionLabel } from './maps'
import type { MapRegion, MapsPhase, MapsStatus } from './maps'

type Picking = { step: 'country' } | { step: 'state'; country: MapRegion } | { step: 'confirm'; country: MapRegion; state: MapRegion | null }
type Feedback = { text: string; failed?: boolean }

const ALL: MapRegion = { code: ALL_STATES, title: 'All states' }
const PHASES: Record<MapsPhase, { title: string; tone: string }> = {
  none: { title: 'No maps yet', tone: '' },
  deleting: { title: 'Deleting maps', tone: '' },
  downloading: { title: 'Downloading maps', tone: '' },
  failed: { title: 'Download stopped', tone: 'warn' },
  queued: { title: 'Download requested', tone: '' },
  outdated: { title: 'Map update needed', tone: 'warn' },
  ready: { title: 'Maps ready', tone: 'good' },
  missing: { title: 'Not downloaded', tone: 'warn' },
}
const date = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })

const DEMO_COUNTRIES: MapRegion[] = [
  { code: 'CA', title: 'Canada' }, { code: 'DE', title: 'Germany' }, { code: 'MX', title: 'Mexico' },
  { code: 'GB', title: 'United Kingdom' }, { code: 'US', title: 'United States' },
]
const DEMO_STATES: MapRegion[] = [{ code: 'CO', title: 'Colorado' }, { code: 'OH', title: 'Ohio' }, { code: 'TX', title: 'Texas' }]
const DEMO: MapsStatus = {
  revision: 1, parked: true, version: 'v1.12.0', country: { code: 'US', title: 'United States' }, state: { code: 'OH', title: 'Ohio' },
  downloadedAt: 1_779_700_800, size: 412_000_000, deleting: false, downloading: false, progress: null,
  pending: false, failed: false, outdated: false,
}

function phaseDetail(phase: MapsPhase, status: MapsStatus) {
  switch (phase) {
    case 'none': return 'Choose a region. The comma downloads its road data over its own internet connection.'
    case 'deleting': return 'The comma is removing its downloaded maps.'
    case 'downloading': return status.progress ?
      `${status.progress.done} of ${status.progress.total} files · ${Math.floor(status.progress.done / status.progress.total * 100)}%` : 'Starting the download.'
    case 'failed': return 'The comma did not get every map file. Check its internet connection, then try again.'
    case 'queued': return 'The comma starts the download once it is online.'
    case 'outdated': return 'The comma reports that its map data needs an update.'
    case 'ready': return ''
    case 'missing': return 'A region is chosen but its maps are not on the comma yet.'
  }
}

export function MapsScreen({ connection, demo }: { connection: CompanionConnection | null; demo: boolean }) {
  const link = connection?.maps ?? null
  const [received, setReceived] = useState<{ owner: CompanionConnection; value: MapsStatus } | null>(null)
  const [demoStatus, setDemoStatus] = useState(DEMO)
  const [pollError, setPollError] = useState('')
  const [retry, setRetry] = useState(0)
  const [picking, setPicking] = useState<Picking | null>(null)
  const [regions, setRegions] = useState<{ kind: 'country' | 'state'; list: MapRegion[] } | null>(null)
  const [regionsError, setRegionsError] = useState('')
  const [query, setQuery] = useState('')
  const [deleting, setDeleting] = useState(false)
  const [sending, setSending] = useState(false)
  const [feedback, setFeedback] = useState<Feedback | null>(null)
  const status = demo ? demoStatus : received?.owner === connection && !pollError ? received.value : null
  const phase = status ? mapsPhase(status) : null
  const changeable = Boolean(status && canChangeMaps(status) && !sending)
  const listKind = picking?.step === 'state' ? 'state' : picking?.step === 'country' ? 'country' : null

  useEffect(() => {
    if (!connection || !link || demo) return
    const owner = connection
    const maps = link
    let request: AbortController | undefined
    let timer: ReturnType<typeof setTimeout> | undefined
    function stop() {
      clearTimeout(timer)
      request?.abort()
    }
    async function poll() {
      stop()
      if (document.visibilityState !== 'visible') return
      const current = new AbortController()
      request = current
      try {
        const value = await maps.get(current.signal)
        if (current.signal.aborted) return
        setReceived({ owner, value })
        setPollError('')
      } catch {
        if (current.signal.aborted) return
        setPollError('Couldn’t read the comma’s maps. Check the connection and try again.')
      }
      timer = setTimeout(() => void poll(), 2500)
    }
    function visibility() { void poll() }
    document.addEventListener('visibilitychange', visibility)
    void poll()
    return () => { stop(); document.removeEventListener('visibilitychange', visibility) }
  }, [connection, link, demo, retry])

  // The demo walks a download through to the end so the screen can be tried without a comma.
  useEffect(() => {
    if (!demo || (!demoStatus.downloading && !demoStatus.deleting && !demoStatus.pending)) return
    const timer = setTimeout(() => setDemoStatus(current => {
      if (current.deleting) return { ...current, deleting: false, country: null, state: null, downloadedAt: null, size: 0 }
      if (!current.downloading) return { ...current, downloading: true, progress: { done: 0, total: 8 } }
      const done = (current.progress?.done ?? 0) + 1
      return done >= 8 ? { ...current, downloading: false, pending: false, progress: null, downloadedAt: Date.now() / 1000, size: 388_000_000 } :
        { ...current, progress: { done, total: 8 } }
    }), 650)
    return () => clearTimeout(timer)
  }, [demo, demoStatus])

  // A sent change is confirmed by the comma's own status, so the note gives way once that changes.
  useEffect(() => { setFeedback(current => current?.failed ? current : null) }, [phase])

  useEffect(() => {
    if (!listKind) return
    let current = true
    setRegions(null)
    setRegionsError('')
    const list = demo ? Promise.resolve(listKind === 'country' ? DEMO_COUNTRIES : DEMO_STATES) : loadRegions(listKind)
    list.then(value => { if (current) setRegions({ kind: listKind, list: value }) },
      (error: unknown) => { if (current) setRegionsError(error instanceof Error ? error.message : 'Could not load the map regions.') })
    return () => { current = false }
  }, [listKind, demo, retry])

  const shown = useMemo(() => {
    if (!regions || regions.kind !== listKind) return null
    const words = query.trim().toLocaleLowerCase()
    const list = words ? regions.list.filter(region => region.title.toLocaleLowerCase().includes(words) || region.code.toLowerCase() === words) :
      regions.list
    return listKind === 'state' && (!words || ALL.title.toLowerCase().includes(words)) ? [ALL, ...list] : list
  }, [regions, listKind, query])

  function choose(region: MapRegion) {
    setQuery('')
    if (picking?.step === 'country') {
      setPicking(region.code === UNITED_STATES ? { step: 'state', country: region } : { step: 'confirm', country: region, state: null })
    } else if (picking?.step === 'state') {
      setPicking({ step: 'confirm', country: picking.country, state: region })
    }
  }

  async function send(work: () => Promise<void>, done: string) {
    setSending(true)
    setFeedback(null)
    try {
      await work()
      setFeedback({ text: done })
      setPicking(null)
      setDeleting(false)
      setRetry(value => value + 1)
    } catch (error) {
      setFeedback({ text: error instanceof Error ? error.message : 'The comma did not accept the change.', failed: true })
    } finally {
      setSending(false)
    }
  }

  function download(country: MapRegion, state: MapRegion | null) {
    void send(async () => {
      if (demo) setDemoStatus(current => ({ ...current, country, state, pending: true, failed: false }))
      else await link?.select(country, state)
    }, 'Download requested.')
  }

  function update() {
    void send(async () => {
      if (demo) setDemoStatus(current => ({ ...current, pending: true, failed: false }))
      else await link?.request('update')
    }, 'Download requested.')
  }

  function remove() {
    void send(async () => {
      if (demo) setDemoStatus(current => ({ ...current, deleting: true }))
      else await link?.request('delete')
    }, 'The comma is deleting its maps.')
  }

  const label = status && regionLabel(status)
  const facts = status && [
    ['Region', label ?? 'None'],
    ['Last download', status.downloadedAt ? date.format(status.downloadedAt * 1000) : '—'],
    ['On the comma', status.size === null ? '—' : status.size > 0 ? displayBytes(status.size) : 'Nothing yet'],
    ...(status.version ? [['mapd', status.version]] : []),
  ]

  return <div className="device-workspace maps-workspace">
    <section className="device-workspace-hero">
      <div className="section-heading">
        <div><h2>Maps</h2><p>Offline road data the comma uses for map speed limits and curves.</p></div>
        {demo ? <span className="device-link-label">Demo</span> :
          connection && <span className="device-link-label">{connection.transport === 'wifi' ? 'Wi-Fi' : 'Bluetooth'}</span>}
      </div>
    </section>

    {!demo && !connection && <ScreenMessage title="Connect to the parked comma"><p>Maps are chosen and downloaded while the comma is parked.</p></ScreenMessage>}
    {!demo && connection && !link && <ScreenMessage title="Update BluePilot on the comma" kind="warning">
      <p>This comma’s BluePilot version can’t manage maps from the app yet.</p>
    </ScreenMessage>}

    {(demo || link) && <section className="device-workspace-card" aria-label="Map status">
      <div className="section-heading">
        <h3>{phase ? <span className={`tone ${PHASES[phase].tone}`}>{PHASES[phase].title}</span> : 'Maps'}</h3>
        {!demo && <button className="text-button" type="button" onClick={() => setRetry(value => value + 1)}>Refresh</button>}
      </div>
      {!status && !pollError && <p role="status">Reading the comma’s maps…</p>}
      {pollError && <p className="error" role="status">{pollError}</p>}
      {status && phase && phaseDetail(phase, status) && <p>{phaseDetail(phase, status)}</p>}
      {status?.downloading && <progress aria-label="Map download" max={status.progress?.total ?? 1}
                                        value={status.progress ? status.progress.done : undefined} />}
      {facts && <dl className="key-value">{facts.map(([name, value]) => <div key={name}><dt>{name}</dt><dd>{value}</dd></div>)}</dl>}
      {status && !status.parked && <p role="status">Park the comma to change its maps.</p>}
      {feedback && <p className={`inline-feedback ${feedback.failed ? 'error' : ''}`} role={feedback.failed ? 'alert' : 'status'}>{feedback.text}</p>}
      {status && !picking && !deleting && <div className="button-row maps-actions">
        {status.country && phase !== 'downloading' && phase !== 'queued' &&
          <button className="compact" type="button" disabled={!changeable} onClick={update}>
            {phase === 'failed' ? 'Try again' : phase === 'missing' ? 'Download' : 'Update maps'}
          </button>}
        <button className={status.country ? 'secondary compact' : 'compact'} type="button" disabled={!changeable}
                onClick={() => { setFeedback(null); setPicking({ step: 'country' }) }}>{status.country ? 'Change region' : 'Choose region'}</button>
        {(status.country || (status.size ?? 0) > 0) &&
          <button className="secondary compact" type="button" disabled={!changeable} onClick={() => setDeleting(true)}>Delete maps</button>}
      </div>}
      {deleting && <ConfirmAction title="Delete all maps?" busy={sending}
        description="This removes every downloaded map from the comma and clears the region. Features that use map data stop until you download maps again."
        action="Delete maps" onCancel={() => setDeleting(false)} onConfirm={remove} />}
    </section>}

    {picking && <section className="device-workspace-card maps-picker" aria-label="Choose a map region">
      {picking.step !== 'confirm' && <div className="section-heading">
        <h3>{picking.step === 'state' ? 'Choose a state' : 'Choose a country'}</h3>
        <button className="text-button" type="button" onClick={() => { setPicking(null); setQuery('') }}>Cancel</button>
      </div>}
      {picking.step === 'confirm' ? <ConfirmAction busy={sending || !changeable}
        title={`Download maps for ${regionLabel({ country: picking.country, state: picking.state })}?`}
        description={picking.state?.code === ALL_STATES ?
          'Every US state is about 6 GB. The comma downloads it over its own internet connection, which can take a long while.' :
          'The comma downloads the map data over its own internet connection. A large region can take a while.'}
        action="Start download" onCancel={() => setPicking(picking.state ? { step: 'state', country: picking.country } : { step: 'country' })}
        onConfirm={() => download(picking.country, picking.state)} /> : <>
        {picking.step === 'state' && <p>Maps for the United States are downloaded one state at a time, or all at once.</p>}
        <label className="field">Find a {picking.step === 'state' ? 'state' : 'country'}
          <input type="search" value={query} placeholder="Search by name" onChange={event => setQuery(event.target.value)} />
        </label>
        {regionsError && <div className="inline-feedback error" role="alert">{regionsError}
          <button className="text-button" type="button" onClick={() => setRetry(value => value + 1)}>Try again</button>
        </div>}
        {!shown && !regionsError && <p role="status">Loading regions…</p>}
        {shown?.length === 0 && <p>No matching regions.</p>}
        {!!shown?.length && <ul className="model-group region-list">
          {shown.map(region => {
            const current = picking.step === 'state' ? status?.country?.code === UNITED_STATES && status.state?.code === region.code :
              status?.country?.code === region.code
            return <li key={region.code}>
              <button type="button" className="secondary model-option" onClick={() => choose(region)}>
                <span>{region.code === ALL_STATES ? 'All states' : region.title}
                  {region.code === ALL_STATES && <small>About 6 GB</small>}</span>
                {current ? <small className="model-selected-label">Current</small> : <span className="chevron" aria-hidden="true">›</span>}
              </button>
            </li>
          })}
        </ul>}
      </>}
    </section>}
  </div>
}
