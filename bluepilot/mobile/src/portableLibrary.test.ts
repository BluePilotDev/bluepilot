import assert from 'node:assert/strict'
import test from 'node:test'
import type { ClipInfo } from './downloads'

const storage = new Map<string, string>()
let failMetadataWrite = false
const shares: string[][] = []
let onShare: (() => Promise<void>) | undefined

Object.assign(globalThis, {
  CapacitorCustomPlatform: { name: 'ios' },
  Capacitor: {
    PluginHeaders: [
      { name: 'Filesystem',
        methods: ['mkdir', 'readdir', 'readFile', 'writeFile', 'stat', 'deleteFile', 'rmdir'].map(name => ({ name, rtype: 'promise' })) },
      { name: 'Share', methods: [{ name: 'share', rtype: 'promise' }] },
    ],
    nativePromise: async (plugin: string, method: string, input: { path: string; data: string; files: string[]; dialogTitle: string }) => {
      if (plugin === 'Share') {
        assert.equal(input.dialogTitle, 'Share saved drive')
        shares.push(input.files)
        await onShare?.()
        return {}
      }
      assert.equal(plugin, 'Filesystem')
      const { path, data } = input
      if (method === 'mkdir') return {}
      if (method === 'readdir') {
        const files = new Map()
        for (const name of storage.keys()) {
          if (!name.startsWith(path + '/')) continue
          const [first, next] = name.slice(path.length + 1).split('/')
          if (!files.has(first)) files.set(first, { name: first, type: next ? 'directory' : 'file', mtime: files.size })
        }
        return { files: [...files.values()] }
      }
      if (method === 'stat') {
        const data = storage.get(path)
        if (!data) throw new Error('File missing')
        return { type: 'file', size: Buffer.from(data, 'base64').length }
      }
      if (method === 'readFile') return { data: storage.get(path) }
      if (method === 'deleteFile') return storage.delete(path)
      if (method === 'rmdir') {
        for (const name of storage.keys()) if (name.startsWith(path + '/')) storage.delete(name)
        return {}
      }
      if (method === 'writeFile') {
        if (failMetadataWrite && path.endsWith('.json')) {
          failMetadataWrite = false
          throw new Error('Cannot write metadata')
        }
        storage.set(path, data)
        return { uri: path }
      }
      throw new Error(method)
    },
  },
})

const { importSavedClips, savedClips, shareSavedDrive } = await import('./downloads.ts')
const { embedClipTimeline, extractClipTimeline } = await import('./portableClip.ts')

const video = Buffer.concat(['ftyp', 'moov', 'mdat'].map(type => {
  const box = Buffer.alloc(16)
  box.writeUInt32BE(box.length)
  box.write(type, 4)
  return box
}))
const info: ClipInfo = {
  timestamp: '2026-01-01T00:00:00', number: 0, metric: true, telemetry: { points: [], events: [], duration: 3 },
  recording: { device: 'original-pairing', route: 'original-drive', last: 5 },
}
const clipFile = (number: number, camera: ClipInfo['camera'] = 'lq', tag?: string) => {
  const telemetry: ClipInfo['telemetry'] = tag ? { ...info.telemetry, events: [{ time: 1, name: tag, kind: 'tag' }] } : info.telemetry
  const bytes = embedClipTimeline(video, { ...info, number, camera, telemetry })
  return new File([bytes], `clip-${number}-${camera}.mp4`)
}
const noProgress = () => {}

test('batch import preserves old downloads, skips repeated files, and continues past a bad selection', async () => {
  storage.clear()
  const id = '12'.repeat(16)
  storage.set(`recordings/${id}.mp4`, video.toString('base64'))
  storage.set(`recordings/${id}.json`, JSON.stringify({ ...info, camera: 'lq', id, bytes: video.length }))
  const files = [clipFile(0), new File([video], 'plain.mp4'), clipFile(1), clipFile(1), clipFile(1, 'wide')]
  const progress: number[] = []
  const signal = new AbortController().signal
  const result = await importSavedClips(files, signal, count => progress.push(count))
  assert.deepEqual(progress, [1, 2, 3, 4, 5])
  assert.equal(result.added, 2)
  assert.equal(result.existing, 2)
  assert.equal(result.failures[0]?.name, 'plain.mp4')
  const clips = await savedClips()
  assert.deepEqual(clips.map(clip => [clip.number, clip.camera]), [[0, 'lq'], [1, 'lq'], [1, 'wide']])
  assert.equal(clips[0].id, id)
  assert.equal((await importSavedClips([files[2], files[4]], signal, noProgress)).existing, 2)
})

test('cancelling between files leaves completed imports and allows a retry of the same selection', async () => {
  storage.clear()
  const files = [clipFile(1), clipFile(2), clipFile(3)]
  const request = new AbortController()
  const result = await importSavedClips(files, request.signal, () => request.abort())
  assert.deepEqual(result, { added: 1, existing: 0, failures: [], cancelled: true })
  assert.deepEqual((await savedClips()).map(clip => clip.number), [1])
  const resumed = await importSavedClips(files, new AbortController().signal, noProgress)
  assert.deepEqual(resumed, { added: 2, existing: 1, failures: [], cancelled: false })
})

test('concurrent imports and a failed metadata write leave at most one complete copy per clip', async () => {
  storage.clear()
  const signal = new AbortController().signal
  const results = await Promise.all([
    importSavedClips([clipFile(0)], signal, noProgress),
    importSavedClips([clipFile(0)], signal, noProgress),
  ])
  assert.equal(results.reduce((total, result) => total + result.added, 0), 1)
  failMetadataWrite = true
  const retried = await importSavedClips([clipFile(1), clipFile(1)], signal, noProgress)
  assert.equal(retried.added, 1)
  assert.equal(retried.failures.length, 1)
  assert.deepEqual((await savedClips()).map(clip => clip.number), [0, 1])
  assert.equal(storage.size, 4)
})

test('one drive share preserves each camera, gap and distinct copy in one native handoff', async () => {
  storage.clear()
  shares.length = 0
  const signal = new AbortController().signal
  await importSavedClips([clipFile(3, 'wide'), clipFile(0), clipFile(0, 'lq', 'Saved bookmark')], signal, noProgress)
  const clips = await savedClips()
  const progress: number[] = []
  assert.equal(await shareSavedDrive(clips, signal, count => progress.push(count)), true)
  assert.deepEqual(progress, [1, 2, 3])
  assert.equal(shares.length, 1)
  const files = shares[0]
  assert.deepEqual(files.map(path => path.split('/').at(-1)), [
    'bluepilot-000001-lq.mp4', 'bluepilot-000001-lq-copy-2.mp4', 'bluepilot-000004-wide.mp4',
  ])
  assert.equal(new Set(files.map(path => path.slice(0, path.lastIndexOf('/')))).size, 1)
  const imported = files.map(path => extractClipTimeline(Buffer.from(storage.get(path)!, 'base64')))
  assert.deepEqual(imported.map(({ info }) => info.number), [0, 0, 3])
  assert.equal(imported[2].info.camera, 'wide')
  assert(imported.every(({ video: data }) => Buffer.from(data).equals(video)))
  assert(imported.some(({ info }) => info.telemetry.events.some(event => event.name === 'Saved bookmark')))
})

test('drive staging cleans up failures and cancellations and keeps the last completed handoff', async () => {
  storage.clear()
  shares.length = 0
  const signal = new AbortController().signal
  await importSavedClips([clipFile(0), clipFile(1)], signal, noProgress)
  const clips = await savedClips()
  assert.equal(await shareSavedDrive(clips, signal, noProgress), true)
  const completed = new Set(storage.keys())
  const cancelled = new AbortController()
  await assert.rejects(shareSavedDrive(clips, cancelled.signal, () => cancelled.abort()), { name: 'AbortError' })
  assert.deepEqual(new Set(storage.keys()), completed)
  assert.equal(shares.length, 1)

  const missing = { ...clips[1], id: 'fe'.repeat(16) }
  await assert.rejects(shareSavedDrive([clips[0], missing], signal, noProgress), /Could not prepare clip 2/)
  assert.deepEqual(new Set(storage.keys()), completed)
  assert.equal(shares.length, 1)

  const entered = Promise.withResolvers<void>()
  const native = Promise.withResolvers<void>()
  onShare = () => { entered.resolve(); return native.promise }
  try {
    const pending = shareSavedDrive(clips, signal, noProgress)
    await entered.promise
    await assert.rejects(shareSavedDrive(clips, signal, noProgress), /already in progress/)
    native.reject(new Error('Share canceled'))
    assert.equal(await pending, false)
    assert.deepEqual(new Set(storage.keys()), completed)
  } finally {
    native.resolve()
    onShare = undefined
  }
})
