import assert from 'node:assert/strict'
import test from 'node:test'
import { parseRecordingRemoval, parseRouteStorageReview } from './companionStorage.ts'

const report = {
  route: 'selected-drive', segments: 3, missing: 0, partial: false,
  sources: [
    { source: 'internal', copies: 2, bytes: 800, locked: 0 },
    { source: 'external', copies: 2, bytes: 900, locked: 1 },
  ],
}

test('accepts a pending reply and physical storage copies across volumes', () => {
  assert.deepEqual(parseRouteStorageReview({ route: report.route, pending: true }, report.route), { route: report.route, pending: true })
  assert.deepEqual(parseRouteStorageReview(report, report.route), report)
  assert.deepEqual(parseRouteStorageReview({ ...report, partial: true, missing: 1 }, report.route),
    { ...report, partial: true, missing: 1 })
})

test('rejects a different route and inconsistent storage totals', () => {
  assert.throws(() => parseRouteStorageReview(report, 'another-drive'), /Reopen/)
  assert.throws(() => parseRouteStorageReview({ ...report, missing: 1 }, report.route), /Invalid/)
  assert.throws(() => parseRouteStorageReview({ ...report, sources: [report.sources[0], report.sources[0]] }, report.route), /Invalid/)
  assert.throws(() => parseRouteStorageReview({ ...report, segments: 5 }, report.route), /Invalid/)
  assert.throws(() => parseRouteStorageReview({ ...report, sources: [{ ...report.sources[0], locked: 3 }] }, report.route), /Invalid/)
})

test('validates route-bound removal reviews and incomplete receipts', () => {
  const route = report.route
  const review = { route, token: 17, segments: 3, copies: 4, bytes: 1_700, expiresIn: 60 }
  assert.deepEqual(parseRecordingRemoval(review, route, 'review'), review)
  const receipt = { route, reviewed: 4, removed: 2 }
  assert.deepEqual(parseRecordingRemoval(receipt, route, 'confirm'), receipt)
  assert.deepEqual(parseRecordingRemoval({ route, pending: true }, route, 'confirm'), { route, pending: true })
  assert.throws(() => parseRecordingRemoval(review, 'another-route', 'review'), /Reopen/)
  assert.throws(() => parseRecordingRemoval({ ...review, token: 2 ** 24 }, route, 'review'), /verified/)
  assert.throws(() => parseRecordingRemoval({ ...receipt, removed: 5 }, route, 'confirm'), /verified/)
  assert.throws(() => parseRecordingRemoval({ route, error: 'Recording storage is busy.' }, route, 'review'), /busy/)
})
