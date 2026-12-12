import { Suspense, lazy } from 'react'
import type { CompanionConnection, LiveConnection } from './bluetooth'
import type { DeviceSnapshot } from './deviceSnapshot'
import type { TransferSection } from './navigation'
import { DiagnosticsScreen } from './DiagnosticsScreen'
import type { DiagnosticsView } from './DiagnosticsScreen'
import { LiveView } from './RoadScene'
import { ScreenBack } from './ScreenUI'
import { TransferCenter } from './TransferCenter'
import { SoftwareScreen } from './SoftwareScreen'
import { BigModelScreen } from './BigModelScreen'
import { ModelsScreen } from './ModelsScreen'
import { MapsScreen } from './MapsScreen'
import type { DeviceHealthState, useDiagnosticsReader } from './useDeviceHealth'

// xterm is large, so the console loads when it is first opened.
const ConsoleScreen = lazy(() => import('./ConsoleScreen').then(module => ({ default: module.ConsoleScreen })))

export type DeviceTool = 'live' | 'console' | 'diagnostics' | 'software' | 'transfers' | 'bigModel' | 'models' | 'maps'

type Health = { snapshot: DeviceSnapshot | null; connected: boolean; loading: boolean; error: string; onRefresh: () => void }

export function DeviceTools({ tool, demo, health, connection, live, identity, remembered, onBack, transferSection, onTransferSection,
                              onDownloads, diagnostics, deviceHealth, diagnosticsView }: {
  tool: DeviceTool; demo: boolean; health: Health; connection: CompanionConnection | null; live: LiveConnection | null
  identity: string | null; remembered: boolean; onBack: () => void
  transferSection: TransferSection; onTransferSection: (view: TransferSection) => void; onDownloads: () => void
  diagnostics: ReturnType<typeof useDiagnosticsReader>; deviceHealth: DeviceHealthState; diagnosticsView?: DiagnosticsView
}) {
  return <>
    <div className="screen-toolbar"><ScreenBack title="Device" onBack={onBack} /></div>
    {tool === 'live' && <LiveView demo={demo} connection={live} parked={connection !== null} remembered={remembered}
                                 livePreview={health.snapshot?.data.livePreview} cameraPreview={health.snapshot?.data.cameraPreview} />}
    {tool === 'console' && <Suspense fallback={<p role="status">Loading the console…</p>}>
      <ConsoleScreen link={connection?.terminal ?? null} demo={demo} />
    </Suspense>}
    {tool === 'diagnostics' && <DiagnosticsScreen link={connection?.diagnostics ?? null} demo={demo} shared={diagnostics} state={deviceHealth}
                                                  key={diagnosticsView} initialView={diagnosticsView}
                                                  support={{ ...health, connection, identity, demo }} />}
    {tool === 'software' && <SoftwareScreen key={identity ?? 'unpaired'} connection={connection} demo={demo} device={health.snapshot} />}
    {tool === 'models' && <ModelsScreen connection={connection} demo={demo} />}
    {tool === 'maps' && <MapsScreen key={identity ?? 'unpaired'} connection={connection} demo={demo} />}
    {tool === 'bigModel' && <BigModelScreen connection={connection} demo={demo} />}
    {tool === 'transfers' && <TransferCenter key={demo ? 'demo' : 'device'} demo={demo} connection={connection} device={health.snapshot}
      section={transferSection} onSection={onTransferSection} onDownloads={onDownloads} />}
  </>
}
