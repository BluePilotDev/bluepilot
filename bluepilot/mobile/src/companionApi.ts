import type { HudSample, LeadSample, SceneSample } from './routeScene'

export type Tab = 'home' | 'device' | 'routes' | 'logs' | 'settings'
export type Camera = 'lq' | 'front' | 'wide' | 'driver'
export type RouteStorage = 'external' | 'mixed'
export type Route = { baseName: string; timestamp: string; segments: number; cameras: Camera[]; storage?: RouteStorage }
export type CatalogRoute = Route & { catalogIndex: number; thumbnailSupported?: boolean }
export type RoutePage = { routes: Route[]; nextOffset: number | null; thumbnails?: boolean; search?: boolean }
export type RouteFilter = { text?: string; camera?: Camera; oldest?: boolean; names?: string[] }
export type RouteSearchPage = { routes: CatalogRoute[]; nextOffset: number | null; total: number }
export type RouteDetails = {
  distance?: string; avgSpeed?: string; topSpeed?: string; size?: string
  startLocation?: string; endLocation?: string; isPreserved?: boolean
  fingerprint?: { carFingerprint?: string }
  driveStats?: { opEngagedPercent?: number; alertCount?: number; disengagementCount?: number; laneChanges?: number; stops?: number }
}
export type ClipRange = { start: number; end: number; drivingOverlay?: true; onroad?: true }
export type ClipPart = { number: number; startFrame: number; endFrame: number }
export type DriveClipRange = { parts: ClipPart[]; camera?: Camera; drivingOverlay?: true; onroad?: true }
export type ExportJob = {
  id: number; state: 'queued' | 'encoding' | 'ready' | 'failed' | 'canceled' | 'saved'; created: number
  first: number; last: number; camera: Camera; drivingOverlay: boolean; duration: number
  /** The comma's own onroad screen, rendered from the drive's full log. */
  onroad?: boolean
  receipt?: number
}
export type Clip = { number: number; start: number; duration: number }
export type RouteLogKind = 'qlog' | 'rlog'
export type RouteLogFile = { name: string; bytes: number }
export type Point = {
  time: number; speedMps?: number; position?: [number, number]; engaged?: boolean
  steeringDeg?: number; brakePressed?: boolean; gasPressed?: boolean
}
/** detail: how a lane change ended, or how long a stop lasted. */
export type RouteEvent = { time: number; name: string; kind: 'alert' | 'disengagement' | 'tag' | 'laneChange' | 'stop'; detail?: string }
export type ActivityChange = [time: number, state: number | null]
export type ClipActivity = Partial<Record<'driver' | 'assist', ActivityChange[]>>
/** scene, leads and hud: the recorded road and readouts for the playback render (routeScene.ts); absent from an older comma. */
export type ClipTelemetry = {
  points: Point[]; events: RouteEvent[]; duration: number; startMs?: number; activity?: ClipActivity
  scene?: SceneSample[]; leads?: LeadSample[]; hud?: HudSample[]
}
export type RouteClip = { number: number; cameras: Camera[]; drivingOverlay?: true }
export type ClipMetrics = {
  speed?: { seconds: number; meters: number; topMps: number }
  assist?: { seconds: number; engaged: number; disengagements: number }
  alerts?: number
  laneChanges?: number
  stops?: number
}
export type ClipTiming = {
  number: number; startMs?: number; endMs?: number
  roadFrames?: number
  cameraFrames?: Partial<Record<Camera, number>>
  cameras?: Partial<Record<Camera, [number, number]>>
  events?: RouteEvent[]
  metrics?: ClipMetrics
}
export type RouteTimingPage = { route: string; clips: ClipTiming[]; nextOffset: number | null; pending?: true }
export type RouteOverview = {
  route: string; clips: RouteClip[]; metric: boolean; details: RouteDetails; timeline?: true; activityTimeline?: true; clipSpans?: true
  routeMetrics?: true
  exportCameras?: Camera[]; exportJobs?: true; keepLonger?: boolean; previewCameras?: Camera[]
  logExport?: true; storageReview?: true; removalReview?: true; clipThumbnails?: true
}
export type DeviceWarning = {
  time: number; level: 'warning' | 'error'; component: 'radio' | 'companion'
  reason?: string; count?: number
}
export type DeviceStatus = {
  revision: number; model: string; bluepilot: string; agnos: string; uptime: number | null
  storage: { total: number; free: number }; radio: boolean; setupError: boolean
  warnings: DeviceWarning[] | null
  livePreview?: boolean
  cameraPreview?: boolean
}
export type SoftwareAction = 'check' | 'download'
export type SoftwareReceipt = { action: SoftwareAction; at: number; waiting: boolean }
export type Submodule = {
  name: string; path: string; url: string; pinned: string; checkedOut: string
  state: 'current' | 'differs' | 'missing'; dirty: boolean; pinnedPresent: boolean
}
export type SubmoduleJob = { state: 'running' | 'done' | 'failed'; target: string; started: number; finished: number | null; error: string }
export type SubmoduleListing = { revision: 1; submodules: Submodule[]; job: SubmoduleJob | null }

export function parseSubmodules(value: unknown): SubmoduleListing {
  const listing = value as SubmoduleListing
  const states = ['current', 'differs', 'missing']
  if (listing?.revision !== 1 || !Array.isArray(listing.submodules) || listing.submodules.some(module =>
    typeof module?.path !== 'string' || typeof module.pinned !== 'string' || typeof module.checkedOut !== 'string' ||
    !states.includes(module.state) || typeof module.dirty !== 'boolean') ||
    (listing.job != null && !['running', 'done', 'failed'].includes(listing.job.state))) {
    throw new Error('Unsupported submodule list from the comma.')
  }
  return listing
}

export type SoftwareSnapshot = {
  revision: 1
  installed: { bluepilot: string; agnos: string; branch: string; commit: string }
  targetBranch: string; candidateCommit: string
  running: boolean; disabled: boolean; busy: boolean
  phase: 'idle' | 'preparing' | 'checking' | 'downloading' | 'applying' | 'lfs' | 'agnos' | 'finalizing'
  available: boolean; prepared: boolean; failures: number; lastCheck: string | null
  relation: 'kept_local' | 'diverged' | null
  percent: number | null; doneBytes: number | null; rate: number | null; agnosTarget: string | null
  actions: Record<SoftwareAction, boolean>
  request?: SoftwareReceipt | null
  history: { time: number; label: string }[]
}

export const CAMERA_NAMES: Record<Camera, string> = {
  lq: 'Low bandwidth',
  front: 'Road',
  wide: 'Wide road',
  driver: 'Driver',
}
export const CAMERAS = Object.keys(CAMERA_NAMES) as Camera[]
export const ROUTE_STORAGE_LABELS: Record<RouteStorage, string> = {
  external: 'External storage',
  mixed: 'Internal + external storage',
}

/** The comma's media server origin from a transfer grant: a private Wi-Fi address or a .local name only. */
export function commaOrigin(input: string) {
  const address = input.trim()
  let url: URL
  try {
    url = new URL(address.includes('://') ? address : `http://${address}`)
  } catch {
    throw new Error('The comma sent an address the app cannot use.')
  }
  const localName = /^[a-z0-9-]+(?:\.[a-z0-9-]+)*\.local$/i.test(url.hostname)
  const ip = url.hostname.split('.').map(Number)
  const localIp = ip.length === 4 && (ip[0] === 10 || (ip[0] === 172 && ip[1] >= 16 && ip[1] <= 31) ||
    (ip[0] === 192 && ip[1] === 168))
  if (!['http:', 'https:'].includes(url.protocol) || (!localName && !localIp) || url.username || url.password ||
    url.pathname !== '/' || url.search || url.hash) {
    throw new Error('The comma sent an address outside its Wi-Fi network.')
  }
  return url.origin
}
