import type { CompanionConnection } from './bluetooth'
import type { CatalogRoute, RouteFilter, RouteSearchPage } from './companionApi'

const SEARCH_HANDLE_BASE = 1 << 23
const CAMERA_IDS = new Set(['lq', 'front', 'wide', 'driver'])

export async function findCatalogRoute(connection: Pick<CompanionConnection, 'getRouteSearch' | 'getRoutes'>,
                                      name: string, signal: AbortSignal): Promise<CatalogRoute | null> {
  signal.throwIfAborted()
  const search = await connection.getRouteSearch({ names: [name] }, 0, signal)
  signal.throwIfAborted()
  if (search) return search.routes.find(route => route.baseName === name) ?? null

  let offset: number | null = 0
  while (offset !== null) {
    const page = await connection.getRoutes(offset)
    signal.throwIfAborted()
    const match = page.routes.find(route => route.baseName === name)
    if (match) return match
    if (page.nextOffset !== null && (!Number.isSafeInteger(page.nextOffset) || page.nextOffset <= offset)) {
      throw new Error('The route catalog did not advance.')
    }
    offset = page.nextOffset
  }
  return null
}

export function parseRouteSearchPage(value: unknown, offset: number): RouteSearchPage {
  if (!value || typeof value !== 'object') throw new Error('Invalid route search reply.')
  const { routes, nextOffset, total, thumbnails } = value as RouteSearchPage & { thumbnails?: boolean }
  if (!Number.isSafeInteger(total) || total < 0 || !Array.isArray(routes) || routes.length > 4 ||
      (nextOffset !== null && (!routes.length || nextOffset !== offset + routes.length || nextOffset >= total)) ||
      routes.some(row => !row || typeof row.baseName !== 'string' || typeof row.timestamp !== 'string' ||
        !Number.isSafeInteger(row.segments) || row.segments < 0 ||
        !Array.isArray(row.cameras) || row.cameras.some(camera => !CAMERA_IDS.has(camera)) ||
        !Number.isSafeInteger(row.catalogIndex) || row.catalogIndex < SEARCH_HANDLE_BASE || row.catalogIndex >= 2 ** 24)) {
    throw new Error('Invalid route search reply.')
  }
  return { routes: routes.map(row => ({ ...row, thumbnailSupported: thumbnails === true })), total, nextOffset }
}

export function routeNameBatches(names: string[]) {
  const batches: string[][] = []
  let batch: string[] = []
  let size = 0
  for (const name of names) {
    const bytes = new TextEncoder().encode(JSON.stringify(name)).length + 1
    if (batch.length === 24 || size + bytes > 1_400) {
      batches.push(batch)
      batch = []
      size = 0
    }
    batch.push(name)
    size += bytes
  }
  if (batch.length) batches.push(batch)
  return batches
}

export function filterLocalRoutes(routes: CatalogRoute[], filter: RouteFilter) {
  const text = filter.text?.trim().toLocaleLowerCase() ?? ''
  const date = new Intl.DateTimeFormat(undefined, { dateStyle: 'medium', timeStyle: 'short' })
  const names = filter.names ? new Set(filter.names) : null
  const matches = routes.filter(route => {
    if ((filter.camera && !route.cameras.includes(filter.camera)) || (names && !names.has(route.baseName))) return false
    if (!text) return true
    const timestamp = Date.parse(route.timestamp)
    const formatted = Number.isFinite(timestamp) ? date.format(timestamp) : ''
    return `${route.baseName} ${route.timestamp} ${formatted}`.toLocaleLowerCase().includes(text)
  })
  return filter.oldest ? matches.reverse() : matches
}
