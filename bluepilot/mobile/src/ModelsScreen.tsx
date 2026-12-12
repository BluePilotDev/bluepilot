import { useEffect, useMemo, useRef, useState } from 'react'
import type { CompanionConnection } from './bluetooth'
import type { AvailableModel, ModelPage, ModelSlot, ModelsStatus } from './models'
import { ConfirmAction, ScreenMessage } from './ScreenUI'

const SLOTS = [['small', 'Small models'], ['big', 'Big models']] as const
type Catalog = { owner: CompanionConnection; page: ModelPage }
type Waiting = { owner: CompanionConnection; slot: ModelSlot; deadline: number } &
  ({ kind: 'refresh'; sync: string } | { kind: 'select'; model: AvailableModel; sawBusy: boolean })

export function ModelsScreen({ connection, demo }: { connection: CompanionConnection | null; demo: boolean }) {
  const [slot, setSlot] = useState<ModelSlot>('small')
  const [result, setResult] = useState<Catalog | null>(null)
  const [received, setReceived] = useState<{ owner: CompanionConnection; data: ModelsStatus } | null>(null)
  const [query, setQuery] = useState('')
  const [favorites, setFavorites] = useState(false)
  const [choice, setChoice] = useState<AvailableModel | null>(null)
  const [waiting, setWaiting] = useState<Waiting | null>(null)
  const [action, setAction] = useState(false)
  const [loadingMore, setLoadingMore] = useState(false)
  const [reload, setReload] = useState(0)
  const [catalogError, setCatalogError] = useState('')
  const [statusError, setStatusError] = useState('')
  const [feedback, setFeedback] = useState<{ text: string; failed?: boolean } | null>(null)
  const live = useRef({ connection, slot })
  live.current = { connection, slot }
  const catalog = result?.owner === connection && result.page.slot === slot ? result.page : null
  const status = received?.owner === connection && !statusError ? received.data : null
  const pending = waiting?.owner === connection ? waiting : null
  const selected = status?.slots[slot]
  const busy = Boolean(status?.busy || pending || action)

  useEffect(() => {
    if (!connection) return
    const owner = connection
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
        const data = await owner.getModelsStatus(current.signal)
        if (current.signal.aborted) return
        setReceived({ owner, data })
        setStatusError('')
      } catch {
        if (current.signal.aborted) return
        setStatusError('Couldn’t read model status. Check Bluetooth and the comma’s BluePilot version.')
      }
      timer = setTimeout(() => void poll(), demo ? 750 : 2500)
    }

    function visibility() { void poll() }
    document.addEventListener('visibilitychange', visibility)
    void poll()
    return () => { stop(); document.removeEventListener('visibilitychange', visibility) }
  }, [connection, demo])

  useEffect(() => {
    setResult(null)
    setCatalogError('')
    setChoice(null)
    setLoadingMore(false)
    if (!connection) return
    const request = new AbortController()
    void connection.getModelPage(slot, 0, request.signal).then(async page => {
      if (request.signal.aborted) return
      setResult({ owner: connection, page })
      const data = await connection.getModelsStatus(request.signal).catch(() => null)
      if (!request.signal.aborted && data) {
        setReceived({ owner: connection, data })
        setStatusError('')
      }
    }).catch(() => {
      if (!request.signal.aborted) setCatalogError('Couldn’t read the available models over Bluetooth.')
    })
    return () => request.abort()
  }, [connection, slot, reload])

  useEffect(() => {
    if (!pending || !status) return
    const state = status.slots[pending.slot]
    if (pending.kind === 'refresh') {
      if (state.sync !== '0' && state.sync !== pending.sync) {
        setWaiting(null)
        setFeedback({ text: 'Model catalog refreshed.' })
        if (slot === pending.slot) setReload(value => value + 1)
      } else if (Date.now() >= pending.deadline) {
        setWaiting(null)
        setFeedback({ text: 'The comma hasn’t refreshed its catalog. Check its internet connection and try again.', failed: true })
      }
    } else if (state.selectedHandle === pending.model.handle) {
      setWaiting(null)
      setFeedback({ text: `${pending.model.name} is selected.` })
    } else if (status.busy && !pending.sawBusy) {
      setWaiting({ ...pending, sawBusy: true })
    } else if (!status.busy && (pending.sawBusy || Date.now() >= pending.deadline)) {
      setWaiting(null)
      setFeedback({ text: 'The comma didn’t confirm this model. Check the Models page on the comma.', failed: true })
    }
  }, [pending, slot, status])

  const groups = useMemo(() => {
    const result = new Map<string, AvailableModel[]>()
    const search = query.trim().toLowerCase()
    for (const item of catalog?.items ?? []) {
      if ((favorites && !item.favorite) || !`${item.name} ${item.group}`.toLowerCase().includes(search)) continue
      const group = item.group || (item.builtIn ? 'Device default' : 'Other models')
      const list = result.get(group) ?? []
      list.push(item)
      result.set(group, list)
    }
    return result
  }, [catalog, favorites, query])

  async function loadMore() {
    if (!connection || !catalog || catalog.nextOffset === null || loadingMore) return
    setLoadingMore(true)
    setCatalogError('')
    try {
      const page = await connection.getModelPage(slot, catalog.nextOffset)
      if (live.current.connection !== connection || live.current.slot !== slot) return
      const existing = new Set(catalog.items.map(item => item.handle))
      if (page.total !== catalog.total || page.items.some(item => existing.has(item.handle))) throw new Error('Catalog changed')
      setResult({ owner: connection, page: { ...page, items: [...catalog.items, ...page.items] } })
    } catch {
      if (live.current.connection === connection && live.current.slot === slot) {
        setCatalogError('Couldn’t read the next page. Reload the catalog to try again.')
      }
    } finally {
      if (live.current.connection === connection && live.current.slot === slot) setLoadingMore(false)
    }
  }

  useEffect(() => {
    if ((!query.trim() && !favorites) || !catalog || catalog.nextOffset === null || loadingMore || catalogError) return
    const queued = setTimeout(() => void loadMore(), 200)
    return () => clearTimeout(queued)
  }, [connection, slot, query, favorites, catalog, loadingMore, catalogError])

  async function applyModel(model: AvailableModel) {
    if (!connection || !status || !catalog || busy) return
    setAction(true)
    setFeedback(null)
    try {
      await connection.selectModel(model.handle)
      if (live.current.connection !== connection) return
      setChoice(null)
      setWaiting({ owner: connection, slot, kind: 'select', model, sawBusy: false, deadline: Date.now() + 20_000 })
    } catch {
      if (live.current.connection === connection) {
        setFeedback({ text: 'Couldn’t request this model. Park the comma and reload its model list.', failed: true })
      }
    } finally { setAction(false) }
  }

  async function refreshCatalog() {
    if (!connection || !selected || busy) return
    setAction(true)
    setFeedback(null)
    try {
      await connection.refreshModelCatalog(slot)
      if (live.current.connection !== connection) return
      setWaiting({ owner: connection, slot, kind: 'refresh', sync: selected.sync, deadline: Date.now() + 21_000 })
    } catch {
      if (live.current.connection === connection) {
        setFeedback({ text: 'Couldn’t request a refresh. Wait for the comma’s model manager and try again.', failed: true })
      }
    } finally { setAction(false) }
  }

  return <div className="model-library device-workspace">
    <section className="device-workspace-hero">
      <div className="section-heading">
        <div><h2>Models</h2><p>Park the comma to change driving models.</p></div>
        {demo && <span className="device-link-label">Demo</span>}
      </div>
      <div className="model-slot-grid" role="group" aria-label="Model libraries">
        {SLOTS.map(([key, name]) => <button type="button" key={key} aria-pressed={key === slot} className="secondary model-slot"
          onClick={() => { setSlot(key); setQuery(''); setFavorites(false); setChoice(null) }}>
          <span>{name}</span>
          <strong>{status?.slots[key].selectedName ?? '—'}</strong>
          {status && <small>Selected · {status.slots[key].origin}</small>}
        </button>)}
      </div>
    </section>
    <section className="device-workspace-card model-catalog">
      <div className="section-heading">
        <div><h3>Available models</h3>
          {catalog && <p>{catalog.items.length < catalog.total ? `${catalog.items.length} of ${catalog.total} loaded` :
            `${catalog.total} ${catalog.total === 1 ? 'model' : 'models'}`}</p>}
        </div>
        {connection && <button className="secondary compact" type="button" disabled={!selected || busy}
          onClick={() => void refreshCatalog()}>Refresh catalog</button>}
      </div>
      {!connection && <ScreenMessage title="Connect over Bluetooth"><p>Park and pair the comma to browse its models.</p></ScreenMessage>}
      {connection && !catalog && !catalogError && <p role="status">Reading models over Bluetooth…</p>}
      {statusError && connection && <p role="status">{statusError}</p>}
      {catalogError && <div className="inline-feedback error" role="alert">{catalogError}
        <button className="text-button" type="button" onClick={() => setReload(value => value + 1)}>Reload list</button>
      </div>}
      {pending && <p className="inline-feedback" role="status">{pending.kind === 'refresh' ?
        'The comma is refreshing its model list.' : `Waiting for the comma to select ${pending.model.name}…`}</p>}
      {!pending && status?.busy && <p className="inline-feedback" role="status">The model manager is busy.</p>}
      {feedback && <p className={`inline-feedback ${feedback.failed ? 'error' : ''}`} role={feedback.failed ? 'alert' : 'status'}>{feedback.text}</p>}
      {catalog?.total === 0 && <ScreenMessage title="No available models">
        <p>Connect the comma to the internet, then refresh this catalog.</p>
      </ScreenMessage>}
      {!!catalog?.total && <>
        <div className="model-catalog-filters">
          <label className="field">Find a model<input type="search" value={query} placeholder="Search names and folders"
            onChange={event => { setQuery(event.target.value); setChoice(null) }} /></label>
          <button type="button" className="secondary compact" aria-pressed={favorites}
            onClick={() => { setFavorites(value => !value); setChoice(null) }}>Favorites</button>
        </div>
        {(query.trim() || favorites) && catalog.nextOffset !== null && !catalogError &&
          <p className="freshness-note" role="status">Checking remaining models…</p>}
        {groups.size === 0 && catalog.nextOffset === null && <p>No matching models.</p>}
        <div className="model-groups">
          {[...groups].map(([name, items]) => <div key={name} className="model-group">
            <h4>{name}</h4>
            <ul>{items.map(item => {
              const current = selected?.selectedHandle === item.handle
              return <li key={item.handle}>
                <button type="button" className="secondary model-option" disabled={busy || !status || current}
                  aria-expanded={choice?.handle === item.handle} onClick={() => { setChoice(item); setFeedback(null) }}>
                  <span>{item.name}{item.favorite && <small>Favorite</small>}</span>
                  {current ? <small className="model-selected-label">Selected</small> : <span className="chevron" aria-hidden="true">›</span>}
                </button>
                {choice?.handle === item.handle && <ConfirmAction title={`Use ${item.name}?`}
                  description={item.builtIn ? 'Use the default model for this slot.' :
                    'The comma’s model manager will download and verify any files it needs. The comma needs internet for a new download.'}
                  action="Select model" busy={busy} onCancel={() => setChoice(null)} onConfirm={() => void applyModel(item)} />}
              </li>
            })}</ul>
          </div>)}
        </div>
        {catalog.nextOffset !== null && <button type="button" className="secondary compact model-load-more" disabled={loadingMore}
          onClick={() => void loadMore()}>{loadingMore ? 'Reading models…' : 'Load more models'}</button>}
      </>}
    </section>
  </div>
}
