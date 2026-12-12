import type { Camera, CatalogRoute, ClipTelemetry, ClipTiming, RouteOverview } from './companionApi'

const STORE = 'recordings'
const RECENT_LIMIT = 6
const DRIVE_BYTE_LIMIT = 1_500_000
const TELEMETRY_LIMIT = 4
export const ROUTE_THUMBNAIL_LIMIT = 96

export type RecentDrive = {
  route: CatalogRoute; overview: RouteOverview; timing: ClipTiming[]; timingComplete: boolean; checkedAt: number
  logs: { number: number; camera: Camera; data: ClipTelemetry }[]
  thumbnail?: string
}

type DriveState = { revision: 1; drives: RecentDrive[] }
let database: Promise<IDBDatabase> | undefined
const forgotten = new Set<string>()

function openDatabase() {
  return database ??= new Promise((resolve, reject) => {
    const request = indexedDB.open('bluepilot-companion-recent-drives', 1)
    request.onupgradeneeded = () => request.result.createObjectStore(STORE)
    request.onsuccess = () => resolve(request.result)
    request.onerror = () => reject(request.error)
  })
}

function readState(value: unknown): RecentDrive[] {
  const state = value as DriveState | null | undefined
  if (state?.revision !== 1 || !Array.isArray(state.drives)) return []
  return state.drives.filter(item => item && typeof item.route?.baseName === 'string' &&
    item.overview?.route === item.route.baseName && item.overview.details && Array.isArray(item.overview.clips) &&
    Array.isArray(item.timing) && Array.isArray(item.logs) && Number.isFinite(item.checkedAt)).slice(0, RECENT_LIMIT)
}

export function retainRecentDrive(current: RecentDrive[], input: RecentDrive) {
  const drive: RecentDrive = { ...input, logs: input.logs.slice(-TELEMETRY_LIMIT) }
  const encoder = new TextEncoder()
  const fits = () => encoder.encode(JSON.stringify(drive)).byteLength <= DRIVE_BYTE_LIMIT
  while (drive.logs.length && !fits()) drive.logs.shift()
  if (drive.timing.length && !fits()) {
    drive.timingComplete = false
    while (drive.timing.length && !fits()) drive.timing = drive.timing.slice(0, Math.floor(drive.timing.length / 2))
  }
  if (!fits()) return current
  return [drive, ...current.filter(item => item.route.baseName !== drive.route.baseName)].slice(0, RECENT_LIMIT)
}

export async function readRecentDrives(identity: string): Promise<RecentDrive[]> {
  try {
    const db = await openDatabase()
    if (forgotten.has(identity)) return []
    return await new Promise((resolve, reject) => {
      const request = db.transaction(STORE).objectStore(STORE).get(identity)
      request.onsuccess = () => resolve(readState(request.result))
      request.onerror = () => reject(request.error)
    })
  } catch {
    return []
  }
}

export async function saveRecentDrive(identity: string, drive: RecentDrive): Promise<RecentDrive[] | null> {
  try {
    const db = await openDatabase()
    if (forgotten.has(identity)) return null
    return await new Promise((resolve, reject) => {
      const transaction = db.transaction(STORE, 'readwrite')
      const store = transaction.objectStore(STORE)
      let next: RecentDrive[] = []
      const request = store.get(identity)
      request.onsuccess = () => {
        next = retainRecentDrive(readState(request.result), drive)
        store.put({ revision: 1, drives: next } satisfies DriveState, identity)
      }
      transaction.oncomplete = () => resolve(next)
      transaction.onabort = () => reject(transaction.error)
    })
  } catch {
    return null
  }
}

function readThumbnails(value: unknown): Map<string, string> {
  const previews = new Map<string, string>()
  if (!Array.isArray(value)) return previews
  for (const row of value.slice(-ROUTE_THUMBNAIL_LIMIT)) {
    if (!Array.isArray(row) || row.length !== 2) continue
    const [name, image] = row
    if (typeof name === 'string' && name.length <= 128 && typeof image === 'string' && image.length <= 3223 &&
        /^data:image\/jpeg;base64,\/9j\/[A-Za-z0-9+/]*={0,2}$/.test(image)) previews.set(name, image)
  }
  return previews
}

export async function readRouteThumbnails(identity: string): Promise<Map<string, string>> {
  try {
    const db = await openDatabase()
    if (forgotten.has(identity)) return new Map()
    return await new Promise((resolve, reject) => {
      const request = db.transaction(STORE).objectStore(STORE).get([identity, 'thumbnails'])
      request.onsuccess = () => resolve(readThumbnails(request.result))
      request.onerror = () => reject(request.error)
    })
  } catch {
    return new Map()
  }
}

export async function saveRouteThumbnail(identity: string, name: string, image: string) {
  try {
    const db = await openDatabase()
    if (forgotten.has(identity)) return
    await new Promise<void>((resolve, reject) => {
      const transaction = db.transaction(STORE, 'readwrite')
      const store = transaction.objectStore(STORE)
      const key = [identity, 'thumbnails']
      const request = store.get(key)
      request.onsuccess = () => {
        const previews = readThumbnails(request.result)
        previews.delete(name)
        previews.set(name, image)
        store.put([...previews].slice(-ROUTE_THUMBNAIL_LIMIT), key)
      }
      transaction.oncomplete = () => resolve()
      transaction.onabort = () => reject(transaction.error)
    })
  } catch {
    // Route browsing still works if this preview could not be saved.
  }
}

export async function removeCachedRecording(identity: string, name: string) {
  try {
    const db = await openDatabase()
    if (forgotten.has(identity)) return
    await new Promise<void>((resolve, reject) => {
      const transaction = db.transaction(STORE, 'readwrite')
      const store = transaction.objectStore(STORE)
      const drives = store.get(identity)
      drives.onsuccess = () => {
        const remaining = readState(drives.result).filter(drive => drive.route.baseName !== name)
        store.put({ revision: 1, drives: remaining } satisfies DriveState, identity)
      }
      const thumbnailKey = [identity, 'thumbnails']
      const saved = store.get(thumbnailKey)
      saved.onsuccess = () => {
        const previews = readThumbnails(saved.result)
        previews.delete(name)
        store.put([...previews], thumbnailKey)
      }
      transaction.oncomplete = () => resolve()
      transaction.onabort = () => reject(transaction.error)
    })
  } catch {
    // The comma already confirmed removal even if the phone cache is unavailable.
  }
}

export async function removeRecentDrives(identity: string) {
  forgotten.add(identity)
  try {
    const db = await openDatabase()
    await new Promise<void>((resolve, reject) => {
      const transaction = db.transaction(STORE, 'readwrite')
      const store = transaction.objectStore(STORE)
      store.delete(identity)
      store.delete([identity, 'thumbnails'])
      transaction.oncomplete = () => resolve()
      transaction.onabort = () => reject(transaction.error)
    })
  } catch {
    // An unavailable local cache does not block forgetting the pairing.
  }
}
