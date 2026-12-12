import { useCallback, useEffect, useRef, useState } from 'react'
import { createRoot } from 'react-dom/client'
import { Capacitor } from '@capacitor/core'
// Global rules load before the component styles that refine them.
import './style.css'
import { RoutesPanel } from './RouteLibrary'
import { DownloadedClips } from './DownloadedClips'
import { CloudRoutes } from './CloudRoutes'
import { RouteListEmpty } from './RouteCards'
import { createDemoConnection, DEMO_DEVICE } from './demoData'
import { useDeviceSnapshot } from './deviceSnapshot'
import type { DeviceSnapshot } from './deviceSnapshot'
import { DeviceTools } from './DeviceTools'
import { ConnectionOptions, WifiOffer, useDevicePairing } from './DeviceConnection'
import { Segments, displayBytes } from './ScreenUI'
import { SettingsScreen } from './SettingsScreen'
import { TransferProvider, useTransfers } from './TransferCenter'
import type { DeviceLink } from './bluetooth'
import type { CatalogRoute, Tab } from './companionApi'
import { HOME, moveHistory, openScreen, startHistory } from './navigation'
import { APP_CONTENT_ID } from './appShell'
import type { Screen } from './navigation'
import { HomeScreen } from './HomeScreen'
import { DeviceOverview } from './DeviceOverview'
import type { DeviceToolLink } from './DeviceOverview'
import { VehicleBadge, VehicleSheet, useVehicleImage, vehicleName } from './VehicleSheet'
import { Icon } from './Instruments'
import { syncNativeTab } from './nativeTabs'
import type { DiagnosticsView } from './DiagnosticsScreen'
import { LogViewer } from './LogViewer'
import { useAcceleratorOverview } from './useAcceleratorOverview'
import { useDeviceHealth, useDiagnosticsReader } from './useDeviceHealth'
import { dismissSplash } from './splash'
import './styles/glass.css'

const TABS = { home: 'Home', device: 'Device', routes: 'Routes', logs: 'Logs', settings: 'Settings' } as const
const ROUTE_SOURCES = [['comma', 'On comma'], ['cloud', 'comma connect'], ['downloads', 'Downloads']] as const

const TAB_ICONS: Record<Tab, JSX.Element> = {
  home: <path d="M3 11l9-7 9 7v9a1 1 0 0 1-1 1h-5v-6H9v6H4a1 1 0 0 1-1-1z" />,
  logs: <path d="M4 6h16M4 12h10M4 18h13" />,
  device: <path d="M8 4v2m4-2v2m4-2v2M8 18v2m4-2v2m4-2v2M4 8h2m-2 4h2m-2 4h2m12-8h2m-2 4h2m-2 4h2M7 6h10a1 1 0 0 1 1 1v10a1 1 0 0 1-1 1H7a1 1 0 0 1-1-1V7a1 1 0 0 1 1-1Zm3 4h4v4h-4z" />,
  routes: <path d="M9 3 5 21M15 3l4 18M12 4v2.5m0 4v3m0 4V20" />,
  settings: <path d="M4 6h10m4 0h2M4 12h4m4 0h8M4 18h12m4 0h0M16 4v4M10 10v4M18 16v4" />,
}

const seenTime = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })

function DeviceFacts({ snapshot, connected, demo }: { snapshot: DeviceSnapshot; connected: boolean; demo?: boolean }) {
  const { data, checkedAt } = snapshot
  return <div className="device-snapshot">
    <dl className="drive-metrics">
      <div><dt>BluePilot</dt><dd>{data.bluepilot || 'Unknown'}</dd></div>
      <div><dt>Free storage</dt><dd>{displayBytes(data.storage.free)}</dd></div>
    </dl>
    {!demo && <p className="freshness-note">{connected ? 'Checked' : 'Last checked'} {seenTime.format(checkedAt)}</p>}
  </div>
}

function DevicePanel({ pairing, snapshot, loading }: {
  pairing: ReturnType<typeof useDevicePairing>
  snapshot: DeviceSnapshot | null
  loading: boolean
}) {
  if (pairing.connection || pairing.remembered) {
    if (!snapshot && !loading) return null
    return <section className="device-summary" aria-label="Comma status">
      <h2>{snapshot?.data.model || 'Comma connected'}</h2>
      {snapshot ? <DeviceFacts snapshot={snapshot} connected={pairing.connection?.mode === 'parked'} /> :
        <p role="status">Reading comma status…</p>}
      {pairing.connection?.mode === 'parked' && <WifiOffer pairing={pairing} />}
    </section>
  }
  if (!pairing.checked) return null
  return <section className="connection-card" aria-labelledby="device-title">
    <div className="connection-indicator" aria-hidden="true"><span /></div>
    <div className="connection-title"><h2 id="device-title">Connect to your comma</h2><p>QR pairing · Bluetooth and Wi-Fi</p></div>
    <p>While parked, open <strong>Settings &gt; Companion</strong> on the comma and choose <strong>Pair phone</strong>.</p>
    <button disabled={!pairing.native || pairing.busy} type="button" onClick={() => void pairing.pair()}>
      {pairing.status === 'scanning' ? 'Scanning…' : pairing.status === 'connecting' ? 'Connecting…' : 'Scan pairing QR'}
    </button>
    {!pairing.native && <p>Open the installed iOS or Android app to scan and connect.</p>}
    {pairing.message && <p className="error" role="alert">{pairing.message}</p>}
  </section>
}

declare global {
  interface Window {
    stepCompanionHistory?: (direction: number) => Tab | null
  }
}

function Companion() {
  const history = useRef(startHistory())
  const [screen, setScreen] = useState(HOME)
  const { tab, tool, source: routeSource } = screen
  const navigate = useCallback((patch: Partial<Screen>, parent = false) => {
    history.current = openScreen(history.current, patch, parent)
    setScreen(history.current.entries[history.current.index])
  }, [])
  const [cloudOpened, setCloudOpened] = useState(false)
  const [cloudDetailOpen, setCloudDetailOpen] = useState(false)
  const showDownloads = routeSource === 'downloads'
  const showCloud = routeSource === 'cloud'
  const [routesOpened, setRoutesOpened] = useState(false)
  const [routeDetailOpen, setRouteDetailOpen] = useState(false)
  const [downloadsOpened, setDownloadsOpened] = useState(false)
  const [downloadDetailOpen, setDownloadDetailOpen] = useState(false)
  const [settingsOpened, setSettingsOpened] = useState(false)
  const [vehicleOpen, setVehicleOpen] = useState(false)
  const [diagnosticsView, setDiagnosticsView] = useState<DiagnosticsView>('health')
  const [logsOpened, setLogsOpened] = useState(false)
  const content = useRef<HTMLElement>(null)
  const [connection, setConnection] = useState<DeviceLink | null>(null)
  const [demo, setDemo] = useState(() => !Capacitor.isNativePlatform() && new URLSearchParams(location.search).get('demo') === '1')
  const [sample] = useState(createDemoConnection)
  const { transfers } = useTransfers()
  const parkedLink = connection?.mode === 'parked' ? connection : null
  const liveLink = connection?.mode === 'live' ? connection : null
  const current = demo ? sample : parkedLink
  const pairing = useDevicePairing({ connection, onConnection: setConnection, enabled: !demo })
  const deviceIdentity = connection?.identity ?? pairing.savedIdentity
  const identity = demo ? sample.identity : deviceIdentity
  const selectDrive = useCallback((route: CatalogRoute | null) => {
    navigate({ drive: route && identity ? { identity, route } : null, managingDrive: false }, route === null)
  }, [identity, navigate])
  const sampleSnapshot = { data: DEMO_DEVICE, checkedAt: 0 }
  const status = useDeviceSnapshot(parkedLink, deviceIdentity, (tab === 'device' || tab === 'home') && !demo)
  const diagnosticsLink = current?.diagnostics ?? null
  const diagnostics = useDiagnosticsReader(diagnosticsLink, demo, pairing.transport ?? 'ble')
  const healthActive = tab === 'home' || (tab === 'device' && (!tool || tool === 'diagnostics')) || vehicleOpen
  const deviceHealth = useDeviceHealth(diagnostics.reader, healthActive)
  const accelerator = useAcceleratorOverview(tab === 'home' ? current : null)
  const linkLabel = demo ? 'Demo' : connection?.mode === 'live' ? 'Bluetooth · onroad' : !parkedLink ? 'Offline' :
    pairing.suspended ? 'Reconnecting' : pairing.transport === 'wifi' ? 'Wi-Fi' :
    diagnostics.reader?.link === 'wifi' ? 'Bluetooth + Wi-Fi' : 'Bluetooth'
  // Still looking for the saved comma: the home screen says so instead of calling it out of range.
  const connecting = !demo && !current && pairing.native &&
    (!pairing.checked || pairing.status === 'reconnecting' || pairing.status === 'connecting')
  const snapshotNow = demo ? sampleSnapshot : status.snapshot
  const health = demo ? { snapshot: sampleSnapshot, connected: true, loading: false, error: '', onRefresh: () => undefined } :
    { ...status, connected: Boolean(parkedLink), onRefresh: status.refresh }
  const activeTransfer = transfers.some(item => !item.demo && item.state === 'running')

  useEffect(() => syncNativeTab(tab), [tab])

  useEffect(() => {
    const select = (event: Event) => {
      const next = (event as Event & { tab?: Tab }).tab
      if (next && Object.hasOwn(TABS, next)) navigate({ tab: next })
    }
    window.stepCompanionHistory = direction => {
      if (direction !== -1 && direction !== 1) return null
      const next = moveHistory(history.current, direction)
      if (next === history.current) return null
      history.current = next
      const current = next.entries[next.index]
      setScreen(current)
      return current.tab
    }
    window.addEventListener('companionTab', select)
    return () => {
      window.removeEventListener('companionTab', select)
      delete window.stepCompanionHistory
    }
  }, [navigate])

  useEffect(() => {
    if (tab === 'routes') setRoutesOpened(true)
    if (tab === 'routes' && showDownloads) setDownloadsOpened(true)
    if (tab === 'routes' && showCloud) setCloudOpened(true)
    if (tab === 'settings') setSettingsOpened(true)
    if (tab === 'logs') setLogsOpened(true)
    content.current?.scrollTo(0, 0)
  }, [tab, tool, showCloud, showDownloads])

  function toggleDemo() {
    setDemo(value => !value)
    const initial = { ...HOME, tab }
    history.current = startHistory(initial)
    setScreen(initial)
  }

  const selectedDrive = screen.drive?.identity === identity ? screen.drive?.route ?? null : null
  const inspecting = tab === 'routes' && ((routeSource === 'comma' && routeDetailOpen) ||
    (showCloud && cloudDetailOpen) || (showDownloads && downloadDetailOpen))
  const wide = tab === 'routes' || tool === 'live' && tab === 'device'
  const vehicle = deviceHealth.health?.vehicle
  const vehicleImage = useVehicleImage(deviceIdentity, vehicle, !demo)
  const runningTransfers = transfers.filter(item => !item.demo && item.state === 'running').length
  const deviceTools: DeviceToolLink[] = [
    { icon: 'live', title: 'Live view', detail: 'On-road telemetry and camera', open: () => navigate({ tool: 'live' }) },
    { icon: 'health', title: 'Health and actions', detail: 'Processes, panda, params, restart', open: () => { setDiagnosticsView('health'); navigate({ tool: 'diagnostics' }) } },
    { icon: 'models', title: 'Models', detail: 'Browse and select driving models', open: () => navigate({ tool: 'models' }) },
    { icon: 'map', title: 'Maps', detail: 'Offline map regions and downloads', open: () => navigate({ tool: 'maps' }) },
    { icon: 'software', title: 'Software', detail: 'Versions, updates and the updater', open: () => navigate({ tool: 'software' }) },
    { icon: 'chip', title: 'Big Model', detail: 'Accelerator status and logs', open: () => navigate({ tool: 'bigModel' }) },
    { icon: 'term', title: 'Console', detail: 'Shell on the comma, with snippets', open: () => navigate({ tool: 'console' }) },
    { icon: 'transfers', title: 'Transfers', detail: activeTransfer && !demo ? 'A clip is downloading' : 'Wi-Fi and download activity',
      open: () => navigate({ tool: 'transfers', transfers: 'activity' }) },
  ]
  const wifiFound = !demo && pairing.native && pairing.remembered && pairing.wifi.choice === 'ask' && pairing.wifi.found ? {
    accept: () => void pairing.wifi.setChoice('on'), decline: () => void pairing.wifi.setChoice('off'),
  } : null
  const homeActions = {
    live: () => navigate({ tab: 'device', tool: 'live' }),
    controls: () => { setDiagnosticsView('actions'); navigate({ tab: 'device', tool: 'diagnostics' }) },
    health: () => { setDiagnosticsView('health'); navigate({ tab: 'device', tool: 'diagnostics' }) },
    support: () => { setDiagnosticsView('support'); navigate({ tab: 'device', tool: 'diagnostics' }) },
    console: () => navigate({ tab: 'device', tool: 'console' }),
    vehicle: () => setVehicleOpen(true),
    routes: () => navigate({ tab: 'routes', source: 'comma' }),
    drive: (route: CatalogRoute) => identity && navigate({ tab: 'routes', source: 'comma', drive: { identity, route }, managingDrive: false }),
    connect: () => navigate({ tab: 'device', tool: null }),
  }
  return (
    <div className={`app-shell gx${wide ? ' routes-main' : ''}${inspecting ? ' route-detail-main' : ''}`}>
      <header className="app-header">
        <div className="app-brand-line">
          <VehicleBadge health={deviceHealth.health} image={vehicleImage} onOpen={() => setVehicleOpen(true)} />
          <button type="button" className="who" onClick={() => navigate({ tab: 'device', tool: null })} aria-label="Device">
            <b>{vehicleName(vehicle?.fingerprint, vehicle?.brand) ?? (demo ? 'Demo comma' : 'BluePilot')}</b>
            <span>{snapshotNow?.data.model || (pairing.remembered ? 'comma' : 'Companion')}</span>
          </button>
          <span className="grow" />
          <button type="button" className={`pill${runningTransfers ? ' busy' : ''}`} aria-label={`Transfers${runningTransfers ? `, ${runningTransfers} running` : ''}`}
                  onClick={() => navigate({ tab: 'device', tool: 'transfers', transfers: 'activity' })}>
            <Icon name="transfers" size={16} color={runningTransfers ? 'var(--accent)' : '#cfdcf2'} />
            {runningTransfers ? <span>{runningTransfers}</span> : null}
          </button>
          {demo ? <button className="pill demo-exit" type="button" onClick={toggleDemo} aria-label="Exit demo">Exit demo</button> :
            <ConnectionOptions pairing={pairing} />}
        </div>
      </header>
      <main id={APP_CONTENT_ID} className="app-content" ref={content}>
        <div className={`app-page tab-${tab}`}>
          <h1 className={`page-title${inspecting || tab === 'device' && tool || tab === 'home' ? ' visually-hidden' : ''}`}>{TABS[tab]}</h1>
          {tab === 'home' && <HomeScreen state={deviceHealth} snapshot={snapshotNow} accelerator={accelerator} connection={current}
            identity={identity} link={linkLabel} demo={demo} wifiFound={wifiFound} connecting={connecting} actions={homeActions} />}
          {tab === 'home' && !demo && !current && <button className="text-button demo-link" type="button" onClick={toggleDemo}>Explore demo</button>}
          <div hidden={tab !== 'device' || Boolean(tool) || demo || Boolean(current)}>
            <DevicePanel pairing={pairing} snapshot={status.snapshot} loading={status.loading} />
          </div>
          {tab === 'device' && (tool ?
            <DeviceTools key={tool} tool={tool} demo={demo} health={health} connection={current} live={liveLink}
                         identity={identity} remembered={pairing.remembered} onBack={() => navigate({ tool: null }, true)}
                         transferSection={screen.transfers} onTransferSection={transfers => navigate({ transfers })}
                         onDownloads={() => navigate({ tab: 'routes', source: 'downloads', download: null })}
                         diagnostics={diagnostics} deviceHealth={deviceHealth} diagnosticsView={diagnosticsView} /> : <>
              {(current || demo) && <DeviceOverview state={deviceHealth} snapshot={snapshotNow} link={linkLabel} tools={deviceTools} />}
              {!demo && !current && <button className="text-button demo-link" type="button" onClick={toggleDemo}>Explore demo</button>}
            </>)}
          {(logsOpened || tab === 'logs') && <div hidden={tab !== 'logs'} className="logs-tab">
            {diagnostics.reader ? <LogViewer reader={diagnostics.reader} onReaderFailed={diagnostics.fallBack} active={tab === 'logs'} autoOpen /> :
              <section className="gx-panel"><h2>Logs</h2><p className="mute">{current || demo ? 'Connecting to the comma’s logs…' :
                'Connect to a parked comma to read its logs.'}</p></section>}
          </div>}
          {tab === 'routes' && (
            <>
              {!inspecting && <div className="rt-source-switch">
                <Segments label="Recording source" options={ROUTE_SOURCES} value={routeSource} onChange={source => navigate({ source })} />
              </div>}
              {routeSource === 'comma' && !identity && <RouteListEmpty title="No comma connected">
                <p>Open <strong>Device</strong> and pair over Bluetooth to browse the comma’s recordings. Saved clips stay in Downloads.</p>
              </RouteListEmpty>}
            </>
          )}
          {(routesOpened || tab === 'routes') && identity && <div hidden={tab !== 'routes' || routeSource !== 'comma'}>
            <RoutesPanel key={identity} identity={identity} connection={current} demo={demo} active={tab === 'routes' && routeSource === 'comma'}
                         selection={selectedDrive} onSelect={selectDrive} onDetailChange={setRouteDetailOpen}
                         managing={screen.managingDrive} onManage={managingDrive => navigate({ managingDrive }, !managingDrive)}
                         onDownloads={() => navigate({ source: 'downloads' })} />
          </div>}
          {(cloudOpened || tab === 'routes' && showCloud) && <div hidden={tab !== 'routes' || !showCloud}>
            <CloudRoutes key={demo ? 'demo-cloud' : 'cloud'} demo={demo} active={tab === 'routes' && showCloud}
                         selectedRoute={screen.uploadedDrive} onSelect={uploadedDrive => navigate({ uploadedDrive }, uploadedDrive === null)}
                         onDetailChange={setCloudDetailOpen} onDownloads={() => navigate({ source: 'downloads' })} />
          </div>}
          {(downloadsOpened || tab === 'routes' && showDownloads) && <div hidden={tab !== 'routes' || !showDownloads}>
            <DownloadedClips key={demo ? 'demo' : 'device'} demo={demo} active={tab === 'routes' && showDownloads}
                             connection={current} identity={identity}
                             selectedClip={screen.download} onSelect={download => navigate({ download }, download === null)}
                             onDetailChange={setDownloadDetailOpen}
                             onStorage={() => navigate({ tab: 'device', tool: 'transfers', transfers: 'storage' })} />
          </div>}
          {(settingsOpened || tab === 'settings') && <div hidden={tab !== 'settings'}>
            <SettingsScreen key={demo ? 'demo' : 'device'} connection={current} liveLink={demo ? null : liveLink} deviceIdentity={identity}
                            demo={demo} active={tab === 'settings'} onDemo={toggleDemo}
                            view={screen.settings} onViewChange={settings => navigate({ settings })}
                            location={{ panel: screen.settingsPanel, sub: screen.settingsSub }}
                            onLocation={(next, parent) => navigate({ settingsPanel: next.panel, settingsSub: next.sub }, parent)} />
          </div>}
        </div>
      </main>
      {vehicleOpen && <VehicleSheet health={deviceHealth.health} image={vehicleImage} onClose={() => setVehicleOpen(false)} />}
      {!Capacitor.isNativePlatform() && (
        <nav className="preview-tabs" aria-label="Companion">
          {(Object.keys(TABS) as Tab[]).map(item => (
            <button type="button" key={item} aria-current={tab === item ? 'page' : undefined}
                    onClick={() => navigate({ tab: item })}>
              <span><svg aria-hidden="true" viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.7"
                         strokeLinecap="round" strokeLinejoin="round">{TAB_ICONS[item]}</svg></span>
              {TABS[item]}
            </button>
          ))}
        </nav>
      )}
    </div>
  )
}

createRoot(document.getElementById('root')!).render(<TransferProvider><Companion /></TransferProvider>)
dismissSplash()
