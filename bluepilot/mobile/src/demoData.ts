import type { CompanionConnection } from './bluetooth'
import { createHotspot } from './hotspot'
import { createDemoDiagnostics, createDemoTerminal } from './demoDiagnostics'
import type { AvailableModel, ModelSlot, ModelsStatus } from './models'
import type { AcceleratorDiagnostics } from './bigModelDiagnostics'
import type { AcceleratorOverview } from './acceleratorOverview'
import { parseCompanionSupport } from './companionSupport'
import type { ActivityChange, CatalogRoute, ClipTelemetry, DeviceStatus, ExportJob } from './companionApi'
import type { HudSample, LeadSample, SceneSample } from './routeScene'
import { filterLocalRoutes } from './routeCatalog'
import type { SavedClip } from './downloads'
import { allowsSettingValue, canRestoreInactive, parseSettings, settingEquals, settingsItems, supportsSettingValue } from './deviceSettings'
import type { DeviceSetting, SettingsCatalog, SettingValue } from './deviceSettings'

export const DEMO_DEVICE: DeviceStatus = {
  revision: 1, model: 'comma four', bluepilot: '8.0.0', agnos: '20.6', uptime: 7400,
  storage: { total: 128e9, free: 81.3e9 }, radio: true, setupError: false,
  warnings: [
    { time: 1779796800, level: 'warning', component: 'radio', reason: 'advertising_failed', count: 3 },
  ],
}

export const DEMO_ACCELERATOR_LOGS: AcceleratorDiagnostics = {
  revision: 1,
  logAvailable: true,
  jetlink: { alerts: [], entries: [
    { code: 'ENGINE_BUILD', severity: 'error', message: 'JetLink reported a model engine problem.', timestamp: 1796678280 },
    { code: 'PROVISIONING', severity: 'warning', message: 'JetLink reported a provisioning problem.', timestamp: 1796678130 },
  ] },
  chestnut: {
    alerts: [{ code: 'PCIE_UNAVAILABLE', severity: 'error', message: 'The Chestnut GPU link is unavailable.', timestamp: null }],
    entries: [{ code: 'STATE_READ_FAILED', severity: 'warning', message: 'The model process could not read Chestnut status.', timestamp: 1796679600 }],
  },
}

const demoLogHistory = (source: 'jetlink' | 'chestnut') => ({
  alerts: DEMO_ACCELERATOR_LOGS[source].alerts,
  recent: DEMO_ACCELERATOR_LOGS[source].entries.map(entry => ({ ...entry, count: 1 })),
})

export const DEMO_SUPPORT = parseCompanionSupport({
  revision: 1,
  services: {
    radio: { state: 'active', result: 'success', restarts: 0 },
    companion: { state: 'active', result: 'success', restarts: 0 },
    network: { state: 'active', result: 'success', restarts: 0 },
  },
  bluetooth: { powered: true, advertisements: 1 },
  wifi: { state: 'connected', hotspotSupported: true },
  events: DEMO_DEVICE.warnings,
  accelerator: { logAvailable: true, jetlink: demoLogHistory('jetlink'), chestnut: demoLogHistory('chestnut') },
})

export function demoAcceleratorOverview(source: 'jetlink' | 'chestnut' | 'none'): AcceleratorOverview {
  const chestnut = source === 'chestnut'
  const connected = source !== 'none'
  const values = chestnut ? { temperature: 62, memoryTemperature: 65, power: 15.8, gpu: 0, clock: 975, fan: 1460, voltage: 5000 } :
    { temperature: 56, power: 13.4, gpu: 37, statusRoundTrip: 4.1 }
  return { revision: 1, source, connected, state: chestnut ? 'failed' : connected ? 'ready' : 'disconnected',
    hostEpoch: 1, transport: connected ? 'usb' : null, usbGeneration: source === 'jetlink' ? 3 : null,
    onDevice: 'Sample local model', external: connected ? 'Sample external model' : null, selectedExternal: null, progress: null,
    readings: connected ? { stamp: 1, ageMs: 0, values } : null }
}

const DEMO_ROUTES: CatalogRoute[] = [
  { baseName: 'demo-morning', timestamp: '2026-05-26T08:14:00', cameras: ['lq', 'front', 'wide'], segments: 5, catalogIndex: 0, storage: 'mixed' },
  { baseName: 'demo-evening', timestamp: '2026-05-25T17:32:00', cameras: ['lq', 'front'], segments: 8, catalogIndex: 1 },
  { baseName: 'demo-weekend', timestamp: '2026-05-23T11:47:00', cameras: ['lq', 'front', 'driver'], segments: 4, catalogIndex: 2 },
]

export function demoTelemetry(number: number): ClipTelemetry {
  const duration = number === 5 ? 40 : 60
  const driver: ActivityChange[] = [[0, 2], [4, 0], [6, 8], [8.4, 0], [17, 4], [17.8, 0], [25.8, 16], [28.3, 0],
    [33.5, null], [35.1, 0], [39, 1], [43.4, 4], [48.3, 0], [50.4, 2], [54.1, 0]]
  const assist: ActivityChange[] = [[0, 0], [4.6, 1], [43, 0]]
  return {
    duration,
    activity: { driver: driver.filter(([time]) => time < duration), assist: assist.filter(([time]) => time < duration) },
    points: Array.from({ length: Math.floor(duration) + 1 }, (_, time) => ({
      time,
      speedMps: 24 + 4.5 * Math.sin((time + number * 7) / 13) + time / 22,
      position: [40.5 + time / 16_000, -85.1 + Math.sin(time / 25) / 250],
      engaged: time > 4 && time < 43,
      steeringDeg: Math.sin(time / 4) * 6.5,
      brakePressed: time >= 39 && time <= 43,
      gasPressed: time < 4 || (time >= 51 && time <= 54),
    })),
    events: [
      { time: 6, name: 'Lane change left', kind: 'laneChange' as const, detail: 'Completed' },
      { time: 26, name: 'steeringRequired', kind: 'alert' },
      { time: 31.5, name: 'Driver bookmark', kind: 'tag' },
      ...(duration > 50 ? [{ time: 48, name: 'Stopped', kind: 'stop' as const, detail: 'for 6 s' }] : []),
      ...(duration > 43 ? [{ time: 43, name: 'driverOverride', kind: 'disengagement' as const }] : []),
    ],
    ...demoScene(duration, number),
  }
}

const GRID = [5, 10, 15, 20, 30, 45, 60, 80]

/** A gently curving road at 2 Hz with a lead that closes in and pulls away, like a qlog's drivingModelData and radarState. */
function demoScene(duration: number, number: number): Pick<ClipTelemetry, 'scene' | 'leads' | 'hud'> {
  const scene: SceneSample[] = []
  const leads: LeadSample[] = []
  for (let time = 0; time <= duration; time += .5) {
    const curve = .0009 * Math.sin((time + number * 9) / 9)
    const path = GRID.map(x => Math.round(curve * x * x * 100))
    // During the lane change at 6 s the lines slide across the car.
    const drift = time >= 6 && time < 9 ? (time - 6) / 3 * 360 : 0
    const left = path.map(y => y - 180 + drift), right = path.map(y => y + 180 + drift)
    scene.push([time, path, left, time > 26 && time < 28 ? null : right])
    leads.push([time, time > 12 && time < 37 ? [32 + 14 * Math.sin(time / 5), Math.round(curve * 900 * 100) / 100] : null])
  }
  // The wheel follows the curve, a 65 mph limit drops to 55 halfway, and the driver glances away once.
  const hud: HudSample[] = []
  for (let time = 0; time <= duration; time += .25) {
    const curve = .0009 * Math.sin((time + number * 9) / 9)
    const away = time > 24 && time < 28.5
    hud.push([time, Math.round((curve * 9000 + Math.sin(time * 1.7) * 1.5) * 10) / 10, time > 4 && time < 43 ? 113 : null,
              time < duration / 2 ? 29.06 : 24.59,
              [1, 1, away ? 1 : 0, away ? Math.max(40, 100 - Math.round((time - 24) * 14)) : 100,
               away ? 24 : Math.round(Math.sin(time / 3) * 6), Math.round(Math.cos(time / 4) * 3)]])
  }
  return { scene, leads, hud }
}

export const DEMO_DOWNLOADS: SavedClip[] = [
  ...([1, 2, 4] as const).map(number => ({
    id: `demo-saved-drive-${number}`, timestamp: DEMO_ROUTES[0].timestamp, number, metric: false, telemetry: demoTelemetry(number),
    bytes: 2_480_000, recording: { device: 'demo', route: DEMO_ROUTES[0].baseName, last: 4,
      clock: { firstMs: 10_000 + number * 60_000, endMs: 70_000 + number * 60_000, originMs: 10_000, driveEndMs: 310_000 } },
  })),
]

export function saveDemoClip(clip: Omit<SavedClip, 'id'>) {
  if (clip.span) {
    DEMO_DOWNLOADS.unshift({ ...clip, id: crypto.randomUUID(), bytes: 2_480_000 })
    return
  }
  const id = `demo-${clip.timestamp}-${clip.number}-${clip.camera ?? 'lq'}-${clip.range?.start ?? ''}-${clip.range?.end ?? ''}-${clip.range?.drivingOverlay ?? ''}`
  if (!DEMO_DOWNLOADS.some(item => item.id === id)) DEMO_DOWNLOADS.unshift({ ...clip, id, bytes: 2_480_000 })
}

const DEMO_MODELS: Record<ModelSlot, AvailableModel[]> = {
  small: [
    { handle: 1, name: 'Road Standard', group: '', builtIn: true, favorite: false },
    { handle: 2, name: 'Clearway', group: 'Road models', builtIn: false, favorite: true },
    { handle: 3, name: 'Northbound', group: 'Road models', builtIn: false, favorite: false },
    { handle: 4, name: 'Open Horizon', group: 'Experimental', builtIn: false, favorite: false },
  ],
  big: [
    { handle: 5, name: 'Accelerator Standard', group: '', builtIn: true, favorite: false },
    { handle: 6, name: 'Wide Horizon', group: 'Accelerator models', builtIn: false, favorite: true },
    { handle: 7, name: 'Pathfinder', group: 'Accelerator models', builtIn: false, favorite: false },
  ],
}

// demo-settings.json's dependencies: the rules that read other settings, from bluepilot/tools/companion_demo_settings.py
type DemoRule = { key: string; equals: SettingValue } | { key: string; op: string; value: number } |
  { not: DemoRule } | { any: DemoRule[] } | { all: DemoRule[] }
type DemoDependency = { rule: DemoRule; reason: string }

function demoPasses(rule: DemoRule, value: (key: string) => SettingValue | undefined): boolean {
  if ('not' in rule) return !demoPasses(rule.not, value)
  if ('any' in rule) return rule.any.some(child => demoPasses(child, value))
  if ('all' in rule) return rule.all.every(child => demoPasses(child, value))
  const current = value(rule.key)
  if (current === undefined) return false
  if ('equals' in rule) return settingEquals(current, rule.equals)
  if (typeof current !== 'number') return false
  return rule.op === '>' ? current > rule.value : rule.op === '<' ? current < rule.value :
    rule.op === '>=' ? current >= rule.value : rule.op === '<=' ? current <= rule.value : false
}

type DemoSettings = {
  catalog: SettingsCatalog; items: DeviceSetting[]; dependencies: Record<string, DemoDependency[]>; fixed: Map<string, string | null>
}

// The demo catalog is the size of every setting on a comma, so it loads with the first settings read.
async function loadDemoSettings(): Promise<DemoSettings> {
  const { default: document } = await import('./demo-settings.json')
  const catalog = parseSettings(document)
  const items = settingsItems(catalog)
  // A reason no other setting can change (the vehicle, the device) stays for the whole demo.
  const fixed = new Map(items.filter(item => item.disabledReason !== null && !item.restorable).map(item => [item.key, item.disabledReason]))
  return { catalog, items, dependencies: document.dependencies as Record<string, DemoDependency[]>, fixed }
}

export function createDemoConnection(): CompanionConnection {
  let settings: Promise<DemoSettings> | undefined
  const demoSettings = () => settings ??= loadDemoSettings()
  const models: ModelsStatus = {
    revision: 1, busy: false, slots: {
      small: { selectedName: DEMO_MODELS.small[0].name, selectedHandle: 1, origin: 'comma', sync: '1' },
      big: { selectedName: DEMO_MODELS.big[0].name, selectedHandle: 5, origin: 'JetLink', sync: '1' },
    },
  }
  const exportKey = 'companion-demo-workspace-exports'
  const prioritized = new Set<string>()
  let previews = { count: 3, bytes: 13_840_000, limit: 24 * 1024 * 1024 }
  const demoExports = (): ExportJob[] => {
    try {
      return (JSON.parse(sessionStorage.getItem(exportKey) ?? '[]') as ExportJob[]).map(job => {
        if (job.state !== 'queued' && job.state !== 'encoding') return job
        const elapsed = Date.now() / 1000 - job.created
        return { ...job, state: elapsed > 2.5 ? 'ready' : elapsed > .4 ? 'encoding' : 'queued' }
      })
    } catch {
      return []
    }
  }
  return {
    mode: 'parked',
    identity: 'demo',
    transport: 'wifi',
    ping: async () => {},
    getSettings: async () => structuredClone((await demoSettings()).catalog),
    setSetting: async (request, value, restoring = false) => {
      const { catalog, items, dependencies, fixed } = await demoSettings()
      const setting = items.find(item => item.handle === request.handle)
      if (!setting || (!allowsSettingValue(setting, value) &&
          !(restoring && canRestoreInactive(catalog, setting) && supportsSettingValue(setting, value)))) {
        throw new Error('This value is unavailable on the demo comma.')
      }
      Object.assign(setting, { value })
      const valueOf = (key: string) => items.find(control => control.key === key)?.value
      for (const item of items) {
        const failing = (dependencies[item.key] ?? []).find(entry => !demoPasses(entry.rule, valueOf))
        item.disabledReason = fixed.get(item.key) ?? failing?.reason ?? null
        if (failing && !fixed.has(item.key)) item.restorable = true
        else delete item.restorable
      }
      return structuredClone(catalog)
    },
    getSoftware: async () => { throw new Error('The demo uses a simulated updater.') },
    requestSoftware: async () => { throw new Error('The demo uses a simulated updater.') },
    getSubmodules: undefined,
    syncSubmodules: undefined,
    getRoutes: async offset => ({ routes: DEMO_ROUTES.slice(offset).map(route => ({ ...route, thumbnailSupported: false })), nextOffset: null }),
    refreshRoutes: async () => {},
    getRouteSearch: async (filter, offset) => {
      const results = filterLocalRoutes(DEMO_ROUTES, filter)
      return { routes: results.slice(offset), nextOffset: null, total: results.length }
    },
    getRouteThumbnail: async () => null,
    getClipThumbnail: async () => null,
    getDeviceStatus: async () => DEMO_DEVICE,
    getSupportDetails: async () => DEMO_SUPPORT,
    getStorage: async (clear = false) => {
      const cleared = clear ? { count: previews.count, bytes: previews.bytes } : undefined
      if (clear) previews = { ...previews, count: 0, bytes: 0 }
      return { revision: 1, disk: DEMO_DEVICE.storage, previews, readyExports: { count: 2, bytes: 19_420_000 }, cleared }
    },
    getModelsStatus: async () => structuredClone(models),
    getModelPage: async (slot, offset) => {
      const items = DEMO_MODELS[slot]
      const end = Math.min(items.length, offset + 3)
      return { revision: 1, slot, total: items.length, items: items.slice(offset, end), nextOffset: end < items.length ? end : null }
    },
    selectModel: async handle => {
      const slot = DEMO_MODELS.small.some(item => item.handle === handle) ? 'small' : 'big'
      const item = DEMO_MODELS[slot].find(value => value.handle === handle)
      if (!item || models.busy) throw new Error('This sample model is unavailable.')
      models.busy = true
      setTimeout(() => {
        models.slots[slot] = { ...models.slots[slot], selectedName: item.name, selectedHandle: item.handle }
        models.busy = false
      }, 550)
    },
    refreshModelCatalog: async slot => {
      setTimeout(() => { models.slots[slot].sync = String(Number(models.slots[slot].sync) + 1) }, 450)
    },
    getAcceleratorDiagnostics: async () => DEMO_ACCELERATOR_LOGS,
    getAcceleratorOverview: async () => demoAcceleratorOverview('jetlink'),
    getRouteOverview: async route => ({
      keepLonger: prioritized.has(route.baseName),
      route: route.baseName,
      metric: false,
      timeline: true,
      activityTimeline: true,
      routeMetrics: true,
      storageReview: true,
      clipSpans: true,
      exportJobs: true,
      exportCameras: route.cameras,
      clips: Array.from({ length: route.segments }, (_, index) => ({
        number: index >= 2 && route.catalogIndex === 0 ? index + 1 : index, cameras: route.cameras,
      })),
      details: {
        distance: '4.8 mi', avgSpeed: '55.3 mph', topSpeed: '64.8 mph', size: '186 MB',
        driveStats: { opEngagedPercent: 76, laneChanges: 4, alertCount: 2, disengagementCount: 1 },
      },
    }),
    setRouteRetention: async (route, keepLonger) => {
      if (keepLonger) prioritized.add(route.baseName)
      else prioritized.delete(route.baseName)
    },
    prepareRecordingRemoval: async () => { throw new Error('Recording removal is unavailable in demo mode.') },
    confirmRecordingRemoval: async () => { throw new Error('Recording removal is unavailable in demo mode.') },
    getRouteStorage: async route => {
      const external = route.storage === 'mixed' ? 2 : 0
      const sources = [{ source: 'internal' as const, copies: route.segments - external, bytes: (route.segments - external) * 37_200_000, locked: 0 }]
      return { route: route.baseName, segments: route.segments, missing: 0, partial: false, sources: external ?
        [...sources, { source: 'external', copies: external, bytes: external * 37_200_000, locked: 0 }] : sources }
    },
    getRouteTiming: async (route, offset) => ({
      route: route.baseName,
      clips: Array.from({ length: Math.min(3, route.segments - offset) }, (_, index) => {
        const position = offset + index
        const number = position >= 2 && route.catalogIndex === 0 ? position + 1 : position
        const telemetry = demoTelemetry(number)
        const startMs = 1_000_000 + number * 60_000
        const endMs = startMs + Math.round(telemetry.duration * 1000)
        const frames = Math.round(telemetry.duration * 20)
        const speeds = telemetry.points.map(point => point.speedMps ?? 0)
        return { number, startMs, endMs, roadFrames: frames,
          cameraFrames: Object.fromEntries(route.cameras.map(camera => [camera, frames])),
          cameras: Object.fromEntries(route.cameras.map(camera => [camera, [startMs, endMs]])), events: telemetry.events,
          metrics: {
            speed: { seconds: telemetry.duration, meters: speeds.reduce((total, speed) => total + speed, 0) / speeds.length *
              telemetry.duration, topMps: Math.max(...speeds) },
            assist: { seconds: telemetry.duration, engaged: Math.min(telemetry.duration, 43) - 4.6,
              disengagements: telemetry.duration > 43 ? 1 : 0 },
            alerts: 2, laneChanges: 1,
          },
        }
      }),
      nextOffset: offset + 3 < route.segments ? offset + 3 : null,
    }),
    getRouteClip: async number => demoTelemetry(number),
    getRouteLogs: async () => ({}),
    authorizeRouteLog: async () => ({ address: null }),
    authorizeCameraPreview: async () => ({ address: null }),
    getExports: async () => demoExports().map(job => ({ ...job, receipt: job.state === 'ready' ? job.id : undefined })),
    queueExport: async (id, range) => {
      const jobs = demoExports()
      const existing = jobs.find(job => job.id === id)
      if (existing) return existing
      const job: ExportJob = {
        id, state: 'queued', created: Date.now() / 1000, camera: range.camera ?? 'lq',
        first: range.parts[0].number, last: range.parts[range.parts.length - 1].number,
        drivingOverlay: range.drivingOverlay === true, onroad: range.onroad === true,
        duration: range.parts.reduce((count, part) => count + part.endFrame - part.startFrame, 0) / 20,
      }
      sessionStorage.setItem(exportKey, JSON.stringify([job, ...jobs].slice(0, 12)))
      return job
    },
    authorizeExport: async () => ({ address: null }),
    finishExport: async (id, saved) => {
      const jobs = demoExports().map(job => job.id === id ? { ...job, state: saved ? 'saved' : 'canceled' } : job)
      sessionStorage.setItem(exportKey, JSON.stringify(jobs))
    },
    acknowledgeExport: async id => {
      const jobs = demoExports().map(job => job.id === id && job.state === 'ready' ? { ...job, state: 'saved' } : job)
      sessionStorage.setItem(exportKey, JSON.stringify(jobs))
    },
    authorizeDownload: async () => ({ address: null }),
    hotspot: createHotspot(async () => null, async () => {}),
    terminal: createDemoTerminal(),
    diagnostics: createDemoDiagnostics(),
    forget: async () => undefined,
    disconnect: async () => undefined,
  }
}
