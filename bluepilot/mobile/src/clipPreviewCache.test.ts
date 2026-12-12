import assert from 'node:assert/strict'
import test from 'node:test'
import { ClipPreviewCache } from './clipPreviewCache.ts'

const mib = 1024 * 1024

function fixture() {
  const released: number[] = []
  const clip = (id: number, bytes = mib) => ({
    bytes, url: `preview-${id}`, save: async () => {},
    release: async () => { released.push(id) },
  })
  return { clip, released }
}

test('preview files distinguish camera tracks in the same clip and evict the least recently used file', () => {
  const { clip, released } = fixture()
  const cache = new ClipPreviewCache()
  cache.add('1:lq', clip(1))
  cache.add('1:front', clip(2))
  cache.add('1:wide', clip(3))
  cache.add('2:lq', clip(4))
  cache.touch('1:lq')
  cache.add('3:wide', clip(5))
  assert.equal(cache.get('1:lq')?.url, 'preview-1')
  assert.equal(cache.get('1:front'), null)
  assert.equal(cache.get('1:wide')?.url, 'preview-3')
  assert.deepEqual(released, [2])
  cache.clear()
  assert.deepEqual(released, [2, 3, 4, 1, 5])
  assert.equal(cache.get('3:wide'), null)
})

test('the video cache enforces the byte budget and an individual retry removes only that clip', () => {
  const { clip, released } = fixture()
  const cache = new ClipPreviewCache()
  cache.add('1:front', clip(1, 14 * mib))
  cache.add('2:wide', clip(2, 8 * mib))
  cache.add('5:front', clip(5, 8 * mib))
  assert.deepEqual(released, [1])
  cache.remove('5:front')
  assert.equal(cache.get('2:wide')?.url, 'preview-2')
  assert.deepEqual(released, [1, 5])
})

test('preloading evicts older files and preserves the playing clip even when the new clip is too large', () => {
  const { clip, released } = fixture()
  const cache = new ClipPreviewCache()
  cache.add('playing', clip(1, 12 * mib))
  cache.add('previous', clip(2, 8 * mib))
  cache.preload('playing', 'upcoming', clip(3, 10 * mib))
  assert.deepEqual(released, [2])
  assert.equal(cache.get('playing')?.url, 'preview-1')
  assert.equal(cache.get('upcoming')?.url, 'preview-3')
  cache.preload('playing', 'too-large', clip(4, 14 * mib))
  assert.deepEqual(released, [2, 4])
  assert.equal(cache.get('too-large'), null)
  assert.equal(cache.get('playing')?.url, 'preview-1')
})
