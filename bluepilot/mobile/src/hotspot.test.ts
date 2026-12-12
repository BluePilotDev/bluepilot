import assert from 'node:assert/strict'
import { createCipheriv, createHmac } from 'node:crypto'
import { test } from 'node:test'

const origin = 'http://172.29.165.1:49152'
const credentials = { address: origin, ssid: 'BluePilot-a1b2c3d4', password: 'ab'.repeat(12), key: 'cd'.repeat(32), expiresIn: 480 }
const trace: string[] = []
const clipKey = '21'.repeat(32)
const movie = Buffer.from('0000ftypisom sample clip')
const nonce = Buffer.alloc(12, 35)
const encryption = createCipheriv('aes-256-gcm', Buffer.from(clipKey, 'hex'), nonce)
encryption.setAAD(Buffer.from('BluePilot Companion v1 clip'))
const sealedClip = Buffer.concat([nonce, encryption.update(movie), encryption.final(), encryption.getAuthTag()])
const files = new Map<string, string>()
const library = new Map<string, string>()
const librarySizes = new Map<string, number>()

const events = new EventTarget()
let onLost: ((event: { ssid: string }) => void) | undefined
let rejectPreparation = false
let holdJoin: (() => Promise<void>) | undefined

Object.assign(globalThis, {
  dispatchEvent: events.dispatchEvent.bind(events),
  CapacitorCustomPlatform: { name: 'android' },
  Capacitor: {
    PluginHeaders: [
      { name: 'Filesystem', methods: ['getUri', 'stat', 'readFile', 'writeFile', 'deleteFile', 'readdir', 'mkdir', 'copy']
        .map(name => ({ name, rtype: 'promise' })) },
      { name: 'FileTransfer', methods: [{ name: 'downloadFile', rtype: 'promise' }] },
      {
        name: 'CompanionHotspot',
        methods: [
          ...['prepare', 'join', 'leave', 'getProof', 'download', 'bindCamera', 'removeListener'].map(name => ({ name, rtype: 'promise' })),
          { name: 'addListener', rtype: 'callback' },
        ],
      },
    ],
    nativeCallback: async (plugin: string, method: string, input: { eventName: string }, callback: typeof onLost) => {
      assert.equal(plugin, 'CompanionHotspot')
      assert.equal(method, 'addListener')
      assert.equal(input.eventName, 'hotspotLost')
      onLost = callback
      return '1'
    },
    nativePromise: async (plugin: string, method: string, input: Record<string, string>) => {
      if (plugin === 'Filesystem') {
        if (method === 'mkdir') return {}
        if (method === 'copy') {
          assert.equal(input.directory, 'CACHE')
          const source = files.get(input.from)
          assert.ok(source)
          library.set(input.to, source)
          return {}
        }
        if (method === 'writeFile' && input.directory !== 'CACHE') {
          library.set(input.path, input.data)
          return { uri: input.path }
        }
        if (method === 'readdir' && input.directory !== 'CACHE') {
          return { files: [...library].map(([path, value]) => ({
            name: path.split('/').at(-1), type: 'file',
            size: librarySizes.get(path) ?? (path.endsWith('.mp4') ? Buffer.from(value, 'base64').length : Buffer.byteLength(value)),
          })) }
        }
        if (method === 'deleteFile' && input.directory !== 'CACHE') {
          library.delete(input.path)
          return {}
        }
        assert.equal(input.directory, 'CACHE')
        if (method === 'readdir') return { files: [...files.keys()].map(name => ({ name, type: 'file' })) }
        if (method === 'getUri') return { uri: input.path }
        if (method === 'readFile') return { data: files.get(input.path) }
        if (method === 'stat') return { size: Buffer.from(files.get(input.path) ?? '', 'base64').length }
        if (method === 'writeFile') {
          files.set(input.path, input.data)
          assert.deepEqual(Buffer.from(input.data, 'base64'), movie)
          return { uri: input.path }
        }
        if (method === 'deleteFile') files.delete(input.path)
        return {}
      }
      if (plugin === 'FileTransfer') {
        assert.equal(method, 'downloadFile')
        assert.equal(input.url, 'http://192.168.20.25:41234/api/companion/download')
        trace.push('sharedDownload')
        files.set(input.path, sealedClip.toString('base64'))
        return {}
      }
      assert.equal(plugin, 'CompanionHotspot')
      trace.push(method)
      if (method === 'prepare' && rejectPreparation) throw new Error('Permission denied')
      if (method === 'join') {
        assert.equal(input.address, origin)
        await holdJoin?.()
      }
      if (method === 'getProof') {
        assert.equal(input.address, origin)
        const proof = createHmac('sha256', Buffer.from(credentials.key, 'hex')).update(Buffer.from(input.nonce, 'hex')).digest('hex')
        return { status: 200, data: { proof } }
      }
      if (method === 'bindCamera') assert.equal(input.address, origin)
      if (method === 'download') {
        assert.equal(input.address, origin)
        assert.match(input.cacheName, /^companion-[0-9a-f]{32}[.]sealed$/)
        files.set(input.cacheName, sealedClip.toString('base64'))
      }
      if (method === 'leave') assert.equal(input.ssid, credentials.ssid)
      return {}
    },
  },
})

const { createHotspot, HOTSPOT_DISCONNECTED, HotspotJoinError } = await import('./hotspot.ts')
const { androidMediaFor } = await import('./hotspotBridge.ts')
const { loadClipPreview, phoneLibraryUsage, removeSavedClip } = await import('./downloads.ts')
const { setDownloadLimit } = await import('./downloadLimit.ts')
const { transferAuthorizedClip } = await import('./clipTransfer.ts')
const { ClipNetworkError } = await import('./mediaConnection.ts')

test('Android prepares before starting Wi-Fi and binds media to the authorized hotspot', async () => {
  const hotspot = createHotspot(async () => { trace.push('start'); return credentials }, async () => { trace.push('stop') })
  assert.equal(androidMediaFor(origin), null)
  await hotspot.join()
  assert.equal(hotspot.address, origin)
  assert.deepEqual(trace.splice(0), ['prepare', 'start', 'join', 'getProof'])
  assert.equal(androidMediaFor('http://172.29.165.1:8089'), null)
  const grant = { address: origin, token: 'x'.repeat(43), key: clipKey, proofKey: credentials.key }
  files.set(`companion-${'42'.repeat(16)}.preview.mp4`, 'abandoned preview')
  files.set(`companion-${'15'.repeat(16)}.sealed`, 'abandoned download')
  files.set('support-summary.txt', 'keep this file')
  const preview = await loadClipPreview(grant, 200, new AbortController().signal)
  assert.match(preview.url, /^companion-[0-9a-f]{32}[.]preview[.]mp4$/)
  assert.equal(files.get('support-summary.txt'), 'keep this file')
  files.delete('support-summary.txt')
  assert.deepEqual([...files.keys()], [preview.url])
  await preview.release()
  assert.equal(files.size, 0)
  const shared = await loadClipPreview({ address: 'http://192.168.20.25:41234', key: clipKey, token: grant.token },
    200, new AbortController().signal)
  await shared.release()
  assert.equal(files.size, 0)
  const disconnected = new Promise(resolve => events.addEventListener(HOTSPOT_DISCONNECTED, resolve, { once: true }))
  onLost?.({ ssid: credentials.ssid })
  await disconnected
  assert.equal(hotspot.active, false)
  assert.equal(androidMediaFor(origin), null)
  await new Promise(resolve => setImmediate(resolve))
  assert.deepEqual(trace.splice(0), ['getProof', 'download', 'sharedDownload', 'removeListener', 'leave', 'stop'])
})

test('saving a cached clip keeps its video until the metadata and file copy finish', async () => {
  const preview = await loadClipPreview({ address: 'http://192.168.20.25:41234', key: clipKey, token: 'x'.repeat(43) },
    200, new AbortController().signal)
  assert.equal(preview.bytes, movie.length)
  const info = Promise.withResolvers<import('./downloads.ts').ClipInfo>()
  const saving = preview.save(info.promise)
  const released = preview.release()
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(files.has(preview.url), true)
  info.resolve({ timestamp: '2025-01-01', number: 0, metric: true, telemetry: { duration: 1, points: [], events: [] } })
  await saving
  await released
  assert.equal(files.size, 0)
  const saved = [...library].find(([filename]) => filename.endsWith('.mp4'))
  assert.equal(saved?.[1], movie.toString('base64'))
  assert.deepEqual(trace.splice(0), ['sharedDownload'])
})

test('concurrent saves share the download limit without deleting existing recordings', async () => {
  const preference = new Map<string, string>()
  const originalStorage = Object.getOwnPropertyDescriptor(globalThis, 'localStorage')
  Object.defineProperty(globalThis, 'localStorage', { configurable: true, value: {
    getItem: (key: string) => preference.get(key) ?? null,
    setItem: (key: string, value: string) => preference.set(key, value),
    removeItem: (key: string) => preference.delete(key),
  } })
  const limit = 250_000_000
  const existing = `recordings/${'f'.repeat(32)}.mp4`
  const previous = await phoneLibraryUsage()
  const info = { timestamp: '2025-01-01', number: 2, metric: false, telemetry: { duration: 1, points: [], events: [] } }
  const oneSave = movie.length + Buffer.byteLength(JSON.stringify({ ...info, id: '0'.repeat(32), bytes: movie.length }))
  library.set(existing, 'fixture')
  librarySizes.set(existing, limit - previous.bytes - oneSave)
  setDownloadLimit(limit, false)
  try {
    const preview = await loadClipPreview({ address: 'http://192.168.20.25:41234', key: clipKey, token: 'x'.repeat(43) },
      200, new AbortController().signal)
    try {
      const result = await Promise.allSettled([preview.save(info), preview.save(info)])
      assert.equal(result[0].status, 'fulfilled')
      assert.equal(result[1].status, 'rejected')
      if (result[1].status === 'rejected') assert.match(result[1].reason.message, /download limit/)
      assert.equal(library.get(existing), 'fixture')
      assert.deepEqual(await phoneLibraryUsage(), { bytes: limit, count: previous.count + 1 })
      const metadata = [...library].find(([path, value]) => path.endsWith('.json') && JSON.parse(value).number === 2)
      assert.ok(metadata)
      const { id } = JSON.parse(metadata[1])
      await removeSavedClip(id)
      await preview.save(info)
      assert.deepEqual(await phoneLibraryUsage(), { bytes: limit, count: previous.count + 1 })
    } finally {
      await preview.release()
    }
  } finally {
    library.delete(existing)
    librarySizes.delete(existing)
    if (originalStorage) Object.defineProperty(globalThis, 'localStorage', originalStorage)
    else Reflect.deleteProperty(globalThis, 'localStorage')
    trace.splice(0)
  }
})

test('Android permission denial leaves the comma hotspot untouched', async () => {
  rejectPreparation = true
  const hotspot = createHotspot(async () => { throw new Error('unexpected start') }, async () => { trace.push('stop') })
  await assert.rejects(hotspot.join(), /Permission denied/)
  assert.equal(hotspot.active, false)
  assert.deepEqual(trace.splice(0), ['prepare'])
  rejectPreparation = false
})

test('camera hotspot sign-in returns the video grant only after checking the paired comma', async () => {
  const cameraKey = '98'.repeat(32)
  const hotspot = createHotspot(async () => ({ ...credentials, cameraKey }), async () => { trace.push('stop') })
  const camera = await hotspot.joinCamera(new AbortController().signal)
  assert.deepEqual(camera, { address: origin, key: cameraKey })
  assert.deepEqual(trace.splice(0), ['prepare', 'join', 'getProof', 'bindCamera'])
  await hotspot.close()
  assert.deepEqual(trace.splice(0), ['removeListener', 'leave', 'stop'])
})

test('cancelling a pending system join stops the camera hotspot immediately and only once', async () => {
  let releaseSystem: () => void = () => {}
  let enteredSystem: () => void = () => {}
  const entered = new Promise<void>(resolve => { enteredSystem = resolve })
  holdJoin = () => new Promise<void>(resolve => { releaseSystem = resolve; enteredSystem() })
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const joined = assert.rejects(hotspot.join(), { name: 'AbortError' })
  await entered
  const closed = hotspot.close()
  await new Promise(resolve => setImmediate(resolve))
  assert.equal(trace.filter(step => step === 'stop').length, 1)
  releaseSystem()
  await joined
  await closed
  holdJoin = undefined
  assert.equal(hotspot.active, false)
  assert.equal(trace.filter(step => step === 'leave').length, 2)
  assert.equal(trace.filter(step => step === 'getProof').length, 0)
  assert.equal(trace.filter(step => step === 'stop').length, 1)
  trace.splice(0)
})

test('leaving playback cancels its Wi-Fi join before the native prompt settles', async () => {
  const entered = Promise.withResolvers<void>()
  const native = Promise.withResolvers<void>()
  holdJoin = () => {
    entered.resolve()
    return native.promise
  }
  const request = new AbortController()
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
  try {
    const transfer = transferAuthorizedClip(connection, async () => ({ address: null }), async () => {
      throw new ClipNetworkError('No shared Wi-Fi')
    }, request.signal)
    const joined = assert.rejects(transfer, { name: 'AbortError' })
    await entered.promise
    request.abort()
    await joined
    assert.equal(trace.filter(step => step === 'stop').length, 1)
  } finally {
    native.resolve()
    await hotspot.close()
    holdJoin = undefined
  }
  assert.equal(hotspot.active, false)
  assert.equal(trace.filter(step => step === 'stop').length, 1)
  assert.equal(trace.filter(step => step === 'getProof').length, 0)
  trace.splice(0)
})

test('cancelling a request waiting for a manually started join leaves that join in progress', async () => {
  const entered = Promise.withResolvers<void>()
  const native = Promise.withResolvers<void>()
  holdJoin = () => {
    entered.resolve()
    return native.promise
  }
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const manual = hotspot.join()
  try {
    await entered.promise
    const request = new AbortController()
    const waiting = assert.rejects(hotspot.join(request.signal), { name: 'AbortError' })
    request.abort()
    await waiting
    assert.equal(trace.includes('stop'), false)
    native.resolve()
    await manual
    assert.equal(hotspot.active, true)
  } finally {
    native.resolve()
    await hotspot.close()
    holdJoin = undefined
    trace.splice(0)
  }
})

test('a route download can share an in-progress manual join and leave it connected', async () => {
  const entered = Promise.withResolvers<void>()
  const native = Promise.withResolvers<void>()
  holdJoin = () => {
    entered.resolve()
    return native.promise
  }
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const manual = hotspot.join()
  try {
    await entered.promise
    const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
    const transfer = transferAuthorizedClip(connection, async () => ({ address: hotspot.address }), async grant => {
      assert.equal(grant.address, origin)
      return 'saved'
    })
    native.resolve()
    const manualLease = await manual
    assert.equal(await transfer, 'saved')
    assert.equal(hotspot.active, true)
    assert.deepEqual(trace.splice(0), ['prepare', 'join', 'getProof'])
    await manualLease.release()
    assert.equal(hotspot.active, false)
    assert.deepEqual(trace.splice(0), ['removeListener', 'leave', 'stop'])
  } finally {
    native.resolve()
    if (hotspot.active) await hotspot.close()
    holdJoin = undefined
    trace.splice(0)
  }
})

test('cancelling the action that initiated a join preserves another action waiting for Wi-Fi', async () => {
  const entered = Promise.withResolvers<void>()
  const native = Promise.withResolvers<void>()
  holdJoin = () => {
    entered.resolve()
    return native.promise
  }
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const controller = new AbortController()
  const cancelled = assert.rejects(hotspot.join(controller.signal), { name: 'AbortError' })
  try {
    await entered.promise
    const other = hotspot.join()
    controller.abort()
    await cancelled
    assert.equal(trace.includes('stop'), false)
    native.resolve()
    const lease = await other
    assert.equal(hotspot.active, true)
    await lease.release()
    assert.deepEqual(trace.splice(0), ['prepare', 'join', 'getProof', 'removeListener', 'leave', 'stop'])
  } finally {
    native.resolve()
    if (hotspot.active) await hotspot.close()
    holdJoin = undefined
    trace.splice(0)
  }
})

test('releasing a stale playback lease leaves a replacement hotspot connected', async () => {
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
  let playback: import('./hotspot.ts').HotspotLease | undefined
  await transferAuthorizedClip(connection, async () => ({ address: hotspot.address }), async grant => {
    if (!grant.address) throw new ClipNetworkError('No shared Wi-Fi')
  }, undefined, lease => { playback = lease })
  assert.ok(playback)
  assert.equal(playback.active, true)
  assert.equal(hotspot.active, true)
  await hotspot.close()
  const manual = await hotspot.join()
  trace.splice(0)
  assert.equal(playback.active, false)
  await playback.release()
  assert.equal(hotspot.active, true)
  assert.deepEqual(trace.splice(0), [])
  await manual.release()
  assert.deepEqual(trace.splice(0), ['removeListener', 'leave', 'stop'])
})

test('a disconnected hotspot releases the phone and retries on shared Wi-Fi before requesting another join', async () => {
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  await hotspot.join()
  trace.splice(0)
  const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
  const shared = 'http://192.168.20.25:41234'
  const grants: string[] = []
  const received = await transferAuthorizedClip(connection, async () => {
    const address = hotspot.address ?? shared
    grants.push(address)
    return { address, token: 'x'.repeat(43), key: clipKey }
  }, async grant => {
    if (grant.address === origin) throw new ClipNetworkError('Disconnected')
    return grant.address
  })
  assert.equal(received, shared)
  assert.deepEqual(grants, [origin, shared])
  assert.deepEqual(trace.splice(0), ['removeListener', 'leave', 'stop'])
})

test('route video uses a fresh hotspot grant once after both the old hotspot and shared Wi-Fi fail', async () => {
  const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
  await hotspot.join()
  trace.splice(0)
  const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
  const request = new AbortController()
  let attempts = 0
  const received = await transferAuthorizedClip(connection, async () => {
    const address = hotspot.address
    return address ? { address, token: 'x'.repeat(43), key: clipKey } : { address: null }
  }, async grant => {
    if (++attempts < 3) throw new ClipNetworkError('Disconnected')
    return grant.address
  }, request.signal)
  assert.equal(received, origin)
  assert.equal(attempts, 3)
  assert.deepEqual(trace.splice(0), ['removeListener', 'leave', 'stop', 'prepare', 'join', 'getProof', 'removeListener', 'leave', 'stop'])
})

test('after a shared join is declined, replay checks local Wi-Fi once without showing a second prompt', async () => {
  const shared = 'http://192.168.20.25:41234'
  for (const address of [shared, null]) {
    const entered = Promise.withResolvers<void>()
    const native = Promise.withResolvers<void>()
    const hotspot = createHotspot(async () => credentials, async () => { trace.push('stop') })
    const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
    holdJoin = () => {
      entered.resolve()
      return native.promise
    }
    const manual = assert.rejects(hotspot.join(), HotspotJoinError)
    try {
      await entered.promise
      const stages: string[] = []
      const transfer = transferAuthorizedClip(connection, async () => ({ address, token: 'x'.repeat(43), key: clipKey }), async grant => {
        if (!grant.address) throw new ClipNetworkError('No shared Wi-Fi')
        return grant.address
      }, undefined, undefined, stage => stages.push(stage))
      const replay = address ? transfer.then(result => assert.equal(result, shared)) :
        assert.rejects(transfer, { message: 'Wi-Fi join declined.' })
      assert.deepEqual(stages, ['joining-hotspot'])
      native.reject(new Error('Wi-Fi join declined.'))
      await Promise.all([manual, replay])
      assert.deepEqual(stages, ['joining-hotspot', 'checking-wifi'])
      assert.deepEqual(trace.splice(0), ['prepare', 'join', 'removeListener', 'leave', 'stop'])
    } finally {
      native.resolve()
      holdJoin = undefined
    }
  }
})

test('a proof mismatch never triggers a new hotspot session', async () => {
  const hotspot = createHotspot(async () => { trace.push('start'); return credentials }, async () => { trace.push('stop') })
  const connection = { identity: 'paired', hotspot } as import('./bluetooth.ts').CompanionConnection
  await assert.rejects(transferAuthorizedClip(connection, async () => ({
    address: 'http://192.168.20.25:41234', token: 'x'.repeat(43), key: clipKey,
  }), async () => { throw new Error('The Wi-Fi endpoint did not match your paired comma.') }), /did not match/)
  assert.deepEqual(trace.splice(0), [])
})
