import assert from 'node:assert/strict'
import { test } from 'node:test'
import { supportsMaps, supportsRepairs } from './protocol.ts'
import { jobText, parseRepairArmed, parseRepairReply, parseRepairs, repairArgument, resetRemoves } from './repairs.ts'

const TARGET = '6dda9787'.padEnd(40, '0')
const actions = { restart_updater: null, ownership: null, discard: 'No update is downloaded.', rebuild: null, reset: 'Ask origin first.' }
const status = { revision: 1, busy: false, prebuilt: false, downloaded: false, job: null, actions }

test('the comma offers repairs with the second capability byte\'s second bit', () => {
  assert.equal(supportsRepairs(Uint8Array.of(5, 255)), false)
  assert.equal(supportsRepairs(Uint8Array.of(5, 255, 1)), false)
  assert.equal(supportsRepairs(Uint8Array.of(5, 255, 3)), true)
  assert.equal(supportsMaps(Uint8Array.of(5, 255, 2)), false)
})

test('arm arguments follow the comma\'s order', () => {
  assert.deepEqual(['restart_updater', 'ownership', 'discard', 'rebuild', 'reset'].map(action => repairArgument(action as never)), [1, 2, 3, 4, 5])
})

test('a status parses, keeping only known result fields', () => {
  const job = { action: 'preview', state: 'done', step: '', started: 1, finished: 2, error: '',
    result: { branch: 'bp-dev', target: TARGET, head: 'not a commit', ahead: 2, changed: -1, staged: true, extra: 'x' } }
  const parsed = parseRepairs({ ...status, job })
  assert.deepEqual(parsed.job?.result, { branch: 'bp-dev', target: TARGET, ahead: 2, staged: true })
  assert.equal(parsed.actions.discard, 'No update is downloaded.')
  assert.equal(parsed.actions.ownership, null)
})

test('an unknown status, job or reason is refused', () => {
  assert.throws(() => parseRepairs({ ...status, revision: 2 }))
  assert.throws(() => parseRepairs({ ...status, job: { action: 'format', state: 'done' } }))
  assert.throws(() => parseRepairs({ ...status, actions: { ...actions, rebuild: 3 } }))
})

test('an armed reset carries the commit it goes to', () => {
  const armed = parseRepairArmed({ action: 'reset', token: 7, expiresIn: 20, preview: { branch: 'bp-dev', target: TARGET, ahead: 1 } })
  assert.ok('token' in armed)
  assert.equal(armed.preview?.target, TARGET)
  assert.throws(() => parseRepairArmed({ action: 'reset', token: 7, expiresIn: 20, preview: {} }))
  assert.throws(() => parseRepairArmed({ action: 'ownership', token: 0, expiresIn: 20 }))
  assert.deepEqual(parseRepairArmed({ action: 'rebuild', error: 'This build came prebuilt.' }), { action: 'rebuild', error: 'This build came prebuilt.' })
  assert.deepEqual(parseRepairReply({ action: 'discard', done: true, detail: 'Removing the downloaded update.' }),
    { action: 'discard', done: true, detail: 'Removing the downloaded update.' })
})

test('a reset lists what it removes', () => {
  assert.deepEqual(resetRemoves({ ahead: 1, changed: 3, staged: true }),
    ['1 local commit origin doesn’t have', '3 changed or untracked files', 'the downloaded update'])
  assert.deepEqual(resetRemoves({ ahead: 0, changed: 0, staged: false }), [])
  assert.deepEqual(resetRemoves({ submodules: 2 }), ['work in 2 submodules, saved on a bp-backup branch in each'])
})

test('the last job reads as a line while it runs and for 15 minutes after', () => {
  const now = 10_000
  const job = { action: 'ownership' as const, state: 'running' as const, step: 'Repairing file ownership', started: now, finished: null,
    error: '', result: {} }
  assert.equal(jobText(job, now), 'File ownership repair: Repairing file ownership…')
  assert.equal(jobText({ ...job, state: 'done', finished: now, result: { paths: 12 } }, now + 60), 'Fixed ownership of 12 files.')
  assert.equal(jobText({ ...job, state: 'failed', finished: now, error: 'The updater didn’t stop' }, now), 'File ownership repair failed: The updater didn’t stop')
  assert.equal(jobText({ ...job, state: 'done', finished: now }, now + 16 * 60), null)
  assert.equal(jobText(null, now), null)
})
