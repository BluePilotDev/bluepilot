import { CapacitorHttp } from '@capacitor/core'

/** Offline OpenStreetMap data that mapd uses on the comma, chosen here and downloaded by the comma itself. */
export type MapRegion = { code: string; title: string }
export type MapsAction = 'update' | 'delete'
export type MapsStatus = {
  revision: 1
  parked: boolean
  version: string | null
  country: MapRegion | null
  state: MapRegion | null
  downloadedAt: number | null
  size: number | null
  deleting: boolean
  downloading: boolean
  progress: { done: number; total: number } | null
  pending: boolean
  failed: boolean
  outdated: boolean
}

export const ALL_STATES = 'All'
export const UNITED_STATES = 'US'
const CODE = /^[A-Z]{2}$/
const MAX_TITLE = 64
const MAX_REGIONS = 400
// The lists the comma's own OSM panel reads: mapd's region codes and names. The bounding boxes in them are not used here.
const SOURCE = 'https://raw.githubusercontent.com/pfeiferj/openpilot-mapd/main/'
const LISTS = { country: 'nation_bounding_boxes.json', state: 'us_states_bounding_boxes.json' } as const

const isTitle = (value: unknown): value is string =>
  typeof value === 'string' && value.trim().length > 0 && value.length <= MAX_TITLE && !/\p{Cc}/u.test(value)
const isRegion = (value: unknown, state = false): value is MapRegion => {
  const region = value as MapRegion
  return typeof region?.code === 'string' && (CODE.test(region.code) || (state && region.code === ALL_STATES)) && isTitle(region.title)
}
const isCount = (value: unknown): value is number => Number.isInteger(value) && (value as number) >= 0 && (value as number) <= 1e7

export function parseMapsStatus(value: unknown): MapsStatus {
  const status = value as MapsStatus
  const progress = status?.progress
  if (status?.revision !== 1 || typeof status.parked !== 'boolean' || typeof status.downloading !== 'boolean' ||
      typeof status.pending !== 'boolean' || typeof status.failed !== 'boolean' || typeof status.outdated !== 'boolean' || typeof status.deleting !== 'boolean' ||
      (status.version !== null && (typeof status.version !== 'string' || status.version.length > 64)) ||
      (status.country !== null && !isRegion(status.country)) ||
      (status.state !== null && (!isRegion(status.state, true) || status.country?.code !== UNITED_STATES)) ||
      (status.downloadedAt !== null && (!Number.isFinite(status.downloadedAt) || status.downloadedAt <= 0 || status.downloadedAt >= 1e11)) ||
      (status.size !== null && (!Number.isSafeInteger(status.size) || status.size < 0)) ||
      (progress !== null && (!isCount(progress?.done) || !isCount(progress.total) || progress.total === 0 || progress.done > progress.total))) {
    throw new Error('Unsupported map status from the comma.')
  }
  return status
}

/** The comma's request: a country, and for the United States a state or all of them. */
export function regionRequest(country: MapRegion, state: MapRegion | null) {
  if (!isRegion(country) || (country.code === UNITED_STATES) !== (state !== null) || (state && !isRegion(state, true))) {
    throw new Error('Choose a country, and a state in the United States.')
  }
  const request = country.code === UNITED_STATES && state ?
    { country: country.code, countryTitle: country.title.trim(), state: state.code, stateTitle: state.title.trim() } :
    { country: country.code, countryTitle: country.title.trim() }
  return new TextEncoder().encode(JSON.stringify(request))
}

/** Codes and names from one of mapd's lists, sorted by name. Entries that are not a two-letter code and a short name are left out. */
export function parseRegionList(value: unknown): MapRegion[] {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw new Error('The map region list could not be read.')
  const regions = Object.entries(value as Record<string, { full_name?: unknown }>).flatMap(([code, entry]) => {
    const title = entry?.full_name
    return CODE.test(code) && isTitle(title) ? [{ code, title: title.trim() }] : []
  })
  if (regions.length === 0 || regions.length > MAX_REGIONS) throw new Error('The map region list could not be read.')
  return regions.sort((a, b) => a.title.localeCompare(b.title))
}

const lists = new Map<keyof typeof LISTS, Promise<MapRegion[]>>()

/** The phone loads the list, as the comma's panel does, so a region can be chosen before the comma is online. */
export function loadRegions(kind: keyof typeof LISTS) {
  let list = lists.get(kind)
  if (!list) {
    list = CapacitorHttp.get({
      url: SOURCE + LISTS[kind], headers: { Accept: 'application/json' }, connectTimeout: 8000, readTimeout: 15000,
      disableRedirects: true, responseType: 'json', webFetchExtra: { redirect: 'error' },
    }).catch(() => { throw new Error('Could not load the map regions. Check your internet connection and try again.') })
      .then(response => {
        if (response.status !== 200) throw new Error('Could not load the map regions. Try again in a minute.')
        return parseRegionList(typeof response.data === 'string' ? JSON.parse(response.data) : response.data)
      })
    list.catch(() => lists.delete(kind))
    lists.set(kind, list)
  }
  return list
}

export function regionLabel(status: Pick<MapsStatus, 'country' | 'state'>) {
  if (!status.country) return null
  if (status.country.code !== UNITED_STATES || !status.state) return status.country.title
  return status.state.code === ALL_STATES ? `${status.country.title}, all states` : `${status.state.title}, ${status.country.title}`
}

export type MapsPhase = 'none' | 'deleting' | 'downloading' | 'failed' | 'queued' | 'outdated' | 'ready' | 'missing'

export function mapsPhase(status: MapsStatus): MapsPhase {
  if (status.deleting) return 'deleting'
  if (status.downloading) return 'downloading'
  if (status.failed) return 'failed'
  if (status.pending) return 'queued'
  if (!status.country) return 'none'
  if (status.outdated) return 'outdated'
  return status.downloadedAt ? 'ready' : 'missing'
}

const REFUSALS = [
  'Park the comma before changing maps.',
  'The comma is downloading maps. Wait for it to finish.',
  'The comma is deleting maps. Try again in a moment.',
  'Choose a map region first.',
]

/** The comma answers a change with 0, or why it did not make it. */
export function mapsReply(reply: Uint8Array) {
  if (reply.length !== 1 || reply[0] > REFUSALS.length) throw new Error('Unexpected reply from the comma.')
  if (reply[0] !== 0) throw new Error(REFUSALS[reply[0] - 1])
}

/** Only one change at a time: the comma refuses others while it is downloading or deleting, or while driving. */
export const canChangeMaps = (status: MapsStatus) => status.parked && !status.downloading && !status.deleting
