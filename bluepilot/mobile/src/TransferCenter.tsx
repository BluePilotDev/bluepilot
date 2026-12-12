import { createContext, useCallback, useContext, useEffect, useRef, useState } from 'react'
import type { ReactNode } from 'react'
import type { CompanionConnection } from './bluetooth'
import { HOTSPOT_DISCONNECTED, supportsHotspot } from './hotspot'
import type { HotspotLease } from './hotspot'
import { Segments, ScreenMessage } from './ScreenUI'
import { StoragePanel } from './StoragePanel'
import type { DeviceSnapshot } from './deviceSnapshot'
import type { TransferSection } from './navigation'

type HotspotState = { connection: CompanionConnection; lease: HotspotLease }
type Transfer = { id: number; label: string; demo: boolean; state: 'running' | 'saved' | 'ready' | 'failed'; message: string }
type TransferOptions = { demo?: boolean; previewSignal?: AbortSignal; logSignal?: AbortSignal; localCopy?: boolean; cloud?: boolean; signal?: AbortSignal }

const TransferContext = createContext<{
  transfers: Transfer[]
  run: <T>(label: string, work: () => Promise<T>, options?: TransferOptions) => Promise<T>
  preload: (request: AbortController, work: () => Promise<void>) => Promise<void>
  hotspot: HotspotState | null
  setHotspot: (state: HotspotState | null) => void
}>({
  transfers: [], run: (_, work) => work(), preload: (_, work) => work(), hotspot: null, setHotspot: () => {},
})

export function TransferProvider({ children }: { children: ReactNode }) {
  const [transfers, setTransfers] = useState<Transfer[]>([])
  const [hotspot, setHotspot] = useState<HotspotState | null>(null)
  const nextId = useRef(0)

  useEffect(() => {
    const disconnected = () => setHotspot(current => current?.lease.active ? current : null)
    window.addEventListener(HOTSPOT_DISCONNECTED, disconnected)
    return () => window.removeEventListener(HOTSPOT_DISCONNECTED, disconnected)
  }, [])

  useEffect(() => {
    if (!hotspot) return
    const timer = setTimeout(() => {
      setHotspot(null)
      void hotspot.lease.release().catch(() => {})
    }, Math.max(0, hotspot.lease.expiresAt - Date.now()))
    return () => clearTimeout(timer)
  }, [hotspot])
  const active = useRef(new Set<boolean>())
  const background = useRef<{ request: AbortController; done: Promise<void> } | null>(null)

  const preload = useCallback((request: AbortController, work: () => Promise<void>) => {
    if (active.current.has(false) || background.current || request.signal.aborted) return Promise.resolve()
    const done = Promise.resolve().then(work).catch(() => {}).finally(() => {
      if (background.current?.request === request) background.current = null
    })
    background.current = { request, done }
    return done
  }, [])

  const run = useCallback(async <T,>(label: string, work: () => Promise<T>,
                                    { demo = false, previewSignal, logSignal, localCopy, cloud, signal = previewSignal ?? logSignal }: TransferOptions = {}) => {
    signal?.throwIfAborted()
    if (active.current.has(demo)) throw new Error('A transfer is already in progress.')
    const id = ++nextId.current
    active.current.add(demo)
    const started: Transfer = { id, label, demo, state: 'running', message: previewSignal ? 'Loading road video' :
      demo ? 'Saving a sample clip' : cloud ? 'Downloading from comma connect' : 'Receiving from the comma' }
    setTransfers(existing => [started, ...existing].slice(0, 8))
    const finish = (state: Transfer['state'], message: string) =>
      setTransfers(existing => existing.map(item => item.id === id ? { ...item, state, message } : item))
    try {
      const warming = demo || localCopy || cloud ? null : background.current
      if (warming) {
        warming.request.abort()
        await warming.done
        signal?.throwIfAborted()
      }
      const result = await work()
      if (signal?.aborted) {
        setTransfers(existing => existing.filter(item => item.id !== id))
      } else if (previewSignal) {
        finish('ready', 'Road video loaded into the temporary preview')
      } else if (logSignal) {
        finish('ready', 'Recording log ready to share')
      } else {
        finish('saved', 'Available in Routes › Downloads')
      }
      return result
    } catch (error) {
      if (signal?.aborted) setTransfers(existing => existing.filter(item => item.id !== id))
      else finish('failed', error instanceof Error ? error.message : 'Transfer failed')
      throw error
    } finally {
      active.current.delete(demo)
    }
  }, [])

  return <TransferContext.Provider value={{ transfers, run, preload, hotspot, setHotspot }}>{children}</TransferContext.Provider>
}

export const useTransfers = () => useContext(TransferContext)

export function TransferCenter({ demo, connection, device, section, onSection, onDownloads }: {
  demo: boolean; connection: CompanionConnection | null; device: DeviceSnapshot | null
  section: TransferSection; onSection: (view: TransferSection) => void; onDownloads: () => void
}) {
  const { transfers, hotspot, setHotspot } = useTransfers()
  const connected = connection !== null
  const hotspotJoined = connected && hotspot?.connection === connection && hotspot.lease.active
  const canJoin = !demo && supportsHotspot() && connected
  const [busy, setBusy] = useState<'joining' | 'leaving' | null>(null)
  const joinRequest = useRef<AbortController | null>(null)
  const [joinError, setJoinError] = useState('')
  const recent = transfers.filter(item => item.demo === demo)
  const [method, setMethod] = useState<'network' | 'hotspot'>(() => supportsHotspot() && !demo ? 'hotspot' : 'network')
  const [joinStatus, setJoinStatus] = useState<'idle' | 'request' | 'joined' | 'failed'>('idle')

  useEffect(() => () => joinRequest.current?.abort(), [connection])

  async function changeHotspot() {
    if (!connection) return
    const request = hotspotJoined ? null : new AbortController()
    joinRequest.current = request
    setJoinError('')
    setBusy(request ? 'joining' : 'leaving')
    try {
      if (request) {
        const lease = await connection.hotspot.join(request.signal)
        if (request.signal.aborted) {
          await lease.release()
          return
        }
        setHotspot({ connection, lease })
      } else {
        try {
          await connection.hotspot.close()
        } finally {
          setHotspot(null)
        }
      }
    } catch (error) {
      if (!request?.signal.aborted) setJoinError(error instanceof Error ? error.message : 'Could not change the comma hotspot.')
    } finally {
      joinRequest.current = null
      setBusy(null)
    }
  }

  return <>
    <Segments label="Transfers section" options={[['activity', 'Transfers'], ['storage', 'Storage']]} value={section} onChange={onSection} />
    {section === 'storage' ? <StoragePanel connection={connection} device={device} demo={demo}
      transferring={recent.some(item => item.state === 'running')} onDownloads={onDownloads} /> : <>
    <section>
      <h2>Wi-Fi connection</h2>
      <Segments label="Wi-Fi setup method" options={[['network', 'Shared network'], ['hotspot', 'Comma hotspot']]}
                value={method} onChange={setMethod} />
      {method === 'network' ? <ScreenMessage title={connected ? 'Shared local Wi-Fi' : 'Connect to your comma'}>
        <p>{connected ? 'Join the same Wi-Fi network as the comma before downloading a clip in Routes.' :
          'Pair over Bluetooth first. Companion receives the download address from the comma.'}</p>
      </ScreenMessage> : <ScreenMessage title={hotspotJoined ? 'Connected to the comma hotspot' :
        joinStatus === 'joined' ? 'Demo hotspot joined' : 'Join the comma hotspot'}>
        <p>{demo ? 'Preview the permission and connection steps for an on-demand Wi-Fi session.' :
          hotspotJoined ? 'This temporary Wi-Fi connection is ready for clip downloads.' :
          !supportsHotspot() ? 'Use shared Wi-Fi on this phone.' :
          connected ? 'The parked comma starts a temporary Wi-Fi network over Bluetooth. Approve the join when your phone asks.' :
          'Connect to the comma over Bluetooth to start its hotspot.'}</p>
        {busy === 'joining' && <>
          <p role="status">Waiting for the phone to join…</p>
          <button className="secondary" type="button" onClick={() => joinRequest.current?.abort()}>Cancel Wi-Fi join</button>
        </>}
        {canJoin && busy !== 'joining' &&
          <button type="button" disabled={busy === 'leaving' || recent.some(item => item.state === 'running')} onClick={() => void changeHotspot()}>
            {busy === 'leaving' ? 'Ending Wi-Fi…' : hotspotJoined ? 'End Wi-Fi session' : 'Connect to hotspot'}
          </button>}
        {joinError && !demo && <p role="alert">{joinError}</p>}
        {demo && <>
          {joinStatus === 'idle' && <button type="button" onClick={() => setJoinStatus('request')}>Join demo hotspot</button>}
          {joinStatus === 'request' && <div className="button-row">
            <button className="secondary compact" type="button" onClick={() => setJoinStatus('failed')}>Decline demo prompt</button>
            <button className="compact" type="button" onClick={() => setJoinStatus('joined')}>Allow demo join</button>
          </div>}
          {joinStatus === 'failed' && <p role="status">Join declined. <button type="button" className="text-button"
            onClick={() => setJoinStatus('idle')}>Try again</button></p>}
          {joinStatus === 'joined' && <button type="button" className="secondary" onClick={() => setJoinStatus('idle')}>End demo session</button>}
        </>}
      </ScreenMessage>}
    </section>
    <section>
      <h2>Recent transfers</h2>
      {recent.length ? <ul className="activity-list">{recent.map(item => <li key={item.id}>
        <div><strong>{item.label}</strong><small>{item.message}</small></div>
        <span className={`status-label ${item.state}`}>{item.state === 'running' ? 'Downloading' : item.state === 'saved' ? 'Saved' : item.state === 'ready' ? 'Ready' : 'Failed'}</span>
      </li>)}</ul> : <p>No transfers in this session.</p>}
    </section>
    </>}
  </>
}
