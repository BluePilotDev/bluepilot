import assert from 'node:assert/strict'
import { test } from 'node:test'
import type { ExportJob } from './companionApi.ts'
import type { SavedClip } from './downloads.ts'
import { savedExportCopy } from './exportDrafts.ts'

const job: ExportJob = {
  id: 41, state: 'ready', created: 1796729318.125, receipt: 2,
  first: 1, last: 2, camera: 'front', drivingOverlay: false, duration: 5,
}
const copy: SavedClip = {
  id: 'saved-fixture', timestamp: '2026-12-08T07:00:00Z', number: job.first, metric: true,
  telemetry: { duration: 5, points: [], events: [] }, span: { last: job.last, camera: job.camera },
  export: { device: 'paired', id: job.id, created: job.created },
}

test('only a saved clip from the matching pairing, job and camera can confirm an export', () => {
  assert.equal(savedExportCopy([copy], 'paired', job), 'confirmed')
  assert.equal(savedExportCopy([copy], 'other', job), null)
  assert.equal(savedExportCopy([copy], 'paired', { ...job, created: job.created + 0.001 }), null)
  assert.equal(savedExportCopy([copy], 'paired', { ...job, last: 3 }), null)
  assert.equal(savedExportCopy([copy], 'paired', { ...job, camera: 'wide' }), null)
})

test('an older saved clip or backend can still use a manual release', () => {
  const legacy = { ...copy, export: { device: 'paired', id: job.id } }
  assert.equal(savedExportCopy([legacy], 'paired', job), 'legacy')
  assert.equal(savedExportCopy([copy], 'paired', { ...job, created: Math.floor(job.created), receipt: undefined }), 'legacy')
})
