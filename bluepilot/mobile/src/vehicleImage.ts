import { Capacitor, CapacitorHttp } from '@capacitor/core'

/**
 * The car's exterior render from Ford's configurator, by VIN: build.ford.com draws the exact model, trim and paint the
 * VIN decodes to, with no account. Angle 4 is the three-quarter front view.
 *
 * The phone asks Ford once per VIN and keeps the image, so the badge and Vehicle sheet show it offline. Only Ford VINs
 * are sent, only from the installed app, and only to build.ford.com.
 */
export const VEHICLE_IMAGE_ANGLE = 4
const MAX_IMAGE_BYTES = 6_000_000
// A failed VIN is asked for again after this long, or when the person asks.
const RETRY_MS = 24 * 3_600_000
const STORE = 'images'

const VIN = /^[A-HJ-NPR-Z0-9]{17}$/

export const validVin = (vin: string | null | undefined): vin is string => typeof vin === 'string' && VIN.test(vin)

export function fordImageUrl(vin: string, angle = VEHICLE_IMAGE_ANGLE) {
  if (!validVin(vin)) throw new Error('Invalid VIN.')
  if (!Number.isInteger(angle) || angle < 1 || angle > 5) throw new Error('Invalid image angle.')
  return `https://build.ford.com/dig/direct/HD-TILE/Vin[${vin}]/EXT/${angle}/vehicle.png?fp_width=1080&fp_height=608&imformat=chrome`
}

/** The data URL for a PNG or JPEG in base64, or null for anything else (Ford answers an unknown VIN with an SVG). */
export function imageDataUrl(base64: string) {
  const text = base64.replace(/\s+/g, '')
  if (!text || Math.floor(text.length * 3 / 4) > MAX_IMAGE_BYTES || !/^[A-Za-z0-9+/]+=*$/.test(text)) return null
  if (text.startsWith('iVBORw0KGgo')) return `data:image/png;base64,${text}`
  if (text.startsWith('/9j/')) return `data:image/jpeg;base64,${text}`
  return null
}

export type VehicleImageRecord = { vin: string; image: string | null; checkedAt: number }

/** Whether the saved record answers for `vin`: an image, or a recent miss that is not asked again yet. */
export function recordCurrent(record: VehicleImageRecord | null, vin: string, now = Date.now()) {
  return record?.vin === vin && (record.image !== null || now - record.checkedAt < RETRY_MS)
}

let database: Promise<IDBDatabase> | undefined

function openDatabase() {
  return database ??= new Promise((resolve, reject) => {
    const request = indexedDB.open('bluepilot-companion-vehicle-images', 1)
    request.onupgradeneeded = () => request.result.createObjectStore(STORE)
    request.onsuccess = () => resolve(request.result)
    request.onerror = () => reject(request.error)
  })
}

function parseRecord(value: unknown): VehicleImageRecord | null {
  const record = value as VehicleImageRecord | null | undefined
  return record && validVin(record.vin) && Number.isFinite(record.checkedAt) &&
    (record.image === null || (typeof record.image === 'string' && record.image.startsWith('data:image/'))) ? record : null
}

/** The image saved for this comma, keyed by its pairing so it shows before the comma reports the VIN again. */
export async function readVehicleImage(identity: string): Promise<VehicleImageRecord | null> {
  try {
    const db = await openDatabase()
    return await new Promise((resolve, reject) => {
      const request = db.transaction(STORE).objectStore(STORE).get(identity)
      request.onsuccess = () => resolve(parseRecord(request.result))
      request.onerror = () => reject(request.error)
    })
  } catch {
    return null
  }
}

async function writeRecord(identity: string, record: VehicleImageRecord | null) {
  try {
    const db = await openDatabase()
    await new Promise<void>((resolve, reject) => {
      const transaction = db.transaction(STORE, 'readwrite')
      const store = transaction.objectStore(STORE)
      if (record) store.put(record, identity)
      else store.delete(identity)
      transaction.oncomplete = () => resolve()
      transaction.onerror = () => reject(transaction.error)
    })
  } catch { /* the image is fetched again next time */ }
}

export const forgetVehicleImage = (identity: string) => writeRecord(identity, null)

/**
 * Asks build.ford.com for the render. `image` is null when Ford answered without one (an unknown VIN gets an SVG
 * placeholder or a refusal); `reached` is false when the phone could not get an answer at all, such as offline.
 */
export async function fetchFordImage(vin: string, angle = VEHICLE_IMAGE_ANGLE): Promise<{ image: string | null; reached: boolean }> {
  if (!Capacitor.isNativePlatform()) return { image: null, reached: false }
  const response = await CapacitorHttp.get({
    url: fordImageUrl(vin, angle),
    // A plain request: Ford's edge answered "Access Denied" (403) when it carried a desktop Chrome User-Agent with
    // ford.com Origin and Referer, and served the PNG without them (checked 2026-12-12).
    headers: { Accept: 'image/png,image/*;q=0.8' },
    connectTimeout: 10_000, readTimeout: 15_000, responseType: 'arraybuffer',
    webFetchExtra: { credentials: 'omit' },
  }).catch(() => null)
  // Ford answers a VIN it cannot draw with a 500 and an SVG placeholder. Rate limits and other server errors are
  // outages, asked again next time rather than remembered as a miss.
  if (!response || response.status === 429 || response.status > 500) return { image: null, reached: false }
  const image = response.status === 200 && typeof response.data === 'string' ? imageDataUrl(response.data) : null
  return { image, reached: true }
}

/**
 * The image for this comma's car: the saved one, or Ford's render fetched and saved when the VIN is new to the phone.
 * A VIN Ford answered without a render for is asked again after a day; an unreachable Ford is asked again next time.
 */
export async function loadVehicleImage(identity: string, vin: string, refresh = false) {
  const saved = await readVehicleImage(identity)
  if (!refresh && recordCurrent(saved, vin)) return saved!.image
  const sameCar = saved?.vin === vin ? saved.image : null
  const { image, reached } = await fetchFordImage(vin)
  if (!reached) return sameCar
  // Keep an earlier image of the same car over a refresh that brought none.
  if (!image && sameCar) return sameCar
  await writeRecord(identity, { vin, image, checkedAt: Date.now() })
  return image
}
