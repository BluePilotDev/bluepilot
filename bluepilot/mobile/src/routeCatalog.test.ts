import assert from 'node:assert/strict'
import test from 'node:test'
import { filterLocalRoutes, findCatalogRoute, parseRouteSearchPage, routeNameBatches } from './routeCatalog.ts'
import type { CatalogRoute } from './companionApi.ts'

const routes: CatalogRoute[] = [
  { baseName: 'newest', timestamp: '2026-12-08T15:00:00', cameras: ['front'], segments: 3, catalogIndex: 1 << 23 },
  { baseName: 'older-drive', timestamp: '2026-11-04T07:30:00', cameras: ['wide'], segments: 2, catalogIndex: (1 << 23) + 53 },
]

test('paged search preserves device handles and enables thumbnail reads for search results', () => {
  const result = parseRouteSearchPage({ routes, total: 18, nextOffset: 9, thumbnails: true }, 7)
  assert.equal(result.nextOffset, 9)
  assert.equal(result.total, 18)
  assert.equal(result.routes[1].catalogIndex, (1 << 23) + 53)
  assert.equal(result.routes[1].thumbnailSupported, true)
  assert.throws(() => parseRouteSearchPage({ routes, total: 18, nextOffset: 7 }, 7))
  assert.throws(() => parseRouteSearchPage({ routes: [{ ...routes[0], catalogIndex: 0 }], total: 1, nextOffset: null }, 0))
})

test('the offline cache can filter and sort any routes already loaded', () => {
  assert.deepEqual(filterLocalRoutes(routes, { camera: 'wide', text: '2026-11-04' }), [routes[1]])
  assert.deepEqual(filterLocalRoutes(routes, { names: ['older-drive'] }), [routes[1]])
  assert.deepEqual(filterLocalRoutes(routes, { oldest: true }), [routes[1], routes[0]])
  assert.deepEqual(filterLocalRoutes(routes, { names: [] }), [])
})

test('bookmark batches retain all names and fit the Bluetooth request limit', () => {
  const names = Array.from({ length: 260 }, (_, i) => `${'long-route--'.repeat(8)}${i}`)
  const batches = routeNameBatches(names)
  assert.deepEqual(batches.flat(), names)
  for (const batch of batches) {
    assert(batch.length <= 24)
    assert(new TextEncoder().encode(JSON.stringify({ names: batch, text: '🚙'.repeat(128), offset: 0 })).length < 2032)
  }
})

test('a reconnect uses the device’s fresh handle for the selected recording name', async () => {
  const route = { ...routes[1], catalogIndex: routes[1].catalogIndex + 18 }
  const lookup = {
    getRouteSearch: async (filter: { names?: string[] }) => {
      assert.deepEqual(filter.names, [route.baseName])
      return { routes: [route], nextOffset: null, total: 1 }
    },
    getRoutes: async () => assert.fail('Exact lookup should not page through the legacy catalog'),
  }
  assert.equal(await findCatalogRoute(lookup, route.baseName, new AbortController().signal), route)
})

test('legacy reconnect can resolve a drive past twelve pages and distinguishes missing from failed', async () => {
  const getRouteSearch = async () => null
  const getRoutes = async (offset: number) => ({
    routes: [offset === 16 ? routes[1] : routes[0]],
    nextOffset: offset < 16 ? offset + 1 : null,
  })
  const signal = new AbortController().signal
  const lookup = { getRouteSearch, getRoutes }
  assert.equal(await findCatalogRoute(lookup, routes[1].baseName, signal), routes[1])
  assert.equal(await findCatalogRoute(lookup, 'removed', signal), null)
  await assert.rejects(findCatalogRoute({ getRouteSearch, getRoutes: async () => ({ routes: [], nextOffset: 0 }) },
    'removed', signal), /did not advance/)

  const controller = new AbortController()
  await assert.rejects(findCatalogRoute({ getRouteSearch, getRoutes: async () => {
    controller.abort()
    return { routes: [], nextOffset: 1 }
  } }, 'removed', controller.signal), { name: 'AbortError' })
})
