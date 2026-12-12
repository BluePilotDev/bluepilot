import assert from 'node:assert/strict'
import { test } from 'node:test'
import { MAX_DISPLAY_BACKUP_BYTES, parseBackupLibrary, parseDisplayBackup, restoreReviewMatches, restoreSettings, reviewDisplayBackup,
  serializeBackupLibrary, serializeDisplayBackup, snapshotSettings } from './displayBackup.ts'
import { customColorArgument, parseSettings, settingsItems } from './deviceSettings.ts'

const backup = {
  created: '2026-12-07T20:00:00.000Z',
  values: { BPShowConfidenceBall: true, BPShowMadsBeam: true, BPSteeringWheelIconStyle: 3, RetiredParam: false },
}

// One panel holding the given items, as the comma's revision 2 catalog would send them.
const catalogOf = (items: Record<string, unknown>[], extra: Record<string, unknown> = {}) => parseSettings({
  revision: 2, compactWrites: true, restoreInactive: false, ...extra,
  panels: [{ id: 'visuals', label: 'Visuals', icon: 'eye', description: 'Onroad display', count: items.length,
    sections: [{ id: 'view', title: 'Driving view', items }] }],
})
const toggle = (handle: number, key: string, label: string, value: boolean, disabledReason: string | null = null, extra = {}) =>
  ({ handle, key, kind: 'toggle', label, value, disabledReason, ...extra })
const named = (value: string, wire: number, label: string) => ({ value, wire: 1 << 30 | wire, label })

test('portable backups round-trip and prior local backups still open', () => {
  assert.deepEqual(parseDisplayBackup(serializeDisplayBackup(backup)), backup)
  const legacy = JSON.stringify({ version: 2, ...backup })
  assert.deepEqual(parseDisplayBackup(legacy, true), backup)
  assert.throws(() => parseDisplayBackup(legacy), /unsupported/)
})

test('backups keyed by param hold any number, switch or named value the comma uses', () => {
  const values = { CameraOffset: -0.04, BPThemePack: 'dashboard', Mads: false }
  assert.deepEqual(parseDisplayBackup(serializeDisplayBackup({ ...backup, values })).values, values)
})

test('damaged and oversized files are rejected before any restore', () => {
  const file = (values: object) => JSON.stringify({ format: 'bluepilot-companion-settings', version: 2, created: backup.created, values })
  assert.throws(() => parseDisplayBackup(file({ BPShowConfidenceBall: null })), /invalid device setting/)
  assert.throws(() => parseDisplayBackup(file({ 'not a param': true })), /invalid device setting/)
  assert.throws(() => parseDisplayBackup(file({})), /invalid number/)
  assert.throws(() => parseDisplayBackup(' '.repeat(MAX_DISPLAY_BACKUP_BYTES + 1)), /32 KB/)
})

test('opens previous portable backups and moves their keys to params', () => {
  const values = { confidenceBall: true, onroadBorder: true, metric: 1, wheelIconStyle: 3, retired: false }
  const migrated = { BPShowConfidenceBall: true, BPHideOnroadBorder: false, IsMetric: true, BPSteeringWheelIconStyle: 3, retired: false }
  const older = JSON.stringify({ format: 'bluepilot-companion-display', version: 1, created: backup.created, values })
  assert.deepEqual(parseDisplayBackup(older).values, migrated)
  const named = JSON.stringify({ format: 'bluepilot-companion-settings', version: 1, created: backup.created,
    values: { themePack: 'dashboard', speedometer: false } })
  assert.deepEqual(parseDisplayBackup(named).values, { BPThemePack: 'dashboard', HideVEgoUI: true })
})

test('reviews the current device catalog, including dependencies and rejected option values', () => {
  const controls = catalogOf([
    toggle(5, 'BPShowConfidenceBall', 'Confidence', false),
    toggle(8, 'BPShowMadsBeam', 'Beam', false, 'Enable confidence first.'),
    { handle: 15, key: 'BPSteeringWheelIconStyle', kind: 'choice', label: 'Wheel', value: 0, disabledReason: null,
      options: [{ value: 0, wire: 0, label: 'Standard' }] },
  ])
  const review = reviewDisplayBackup(backup, controls)
  assert.equal(review.missing, 1)
  assert.deepEqual(review.items.map(item => [item.label, item.state, item.before, item.after]), [
    ['Confidence', 'change', 'Off', 'On'], ['Beam', 'dependent', 'Off', 'On'], ['Wheel', 'incompatible', 'Standard', null],
  ])
})

test('the review marks settings that change how the car drives', () => {
  const controls = catalogOf([toggle(1, 'Mads', 'Enable MADS', true, null, { driving: true }), toggle(2, 'BPShowConfidenceBall', 'Confidence', false)])
  const review = reviewDisplayBackup({ ...backup, values: { Mads: false, BPShowConfidenceBall: true } }, controls)
  assert.deepEqual(review.items.map(item => [item.key, item.driving]), [['Mads', true], ['BPShowConfidenceBall', false]])
})

test('restores dependent values in both directions and round-trips device-supplied named choices', async () => {
  let parent = false
  let child = false
  let theme = ''
  const readCatalog = () => catalogOf([
    toggle(1, 'parent', 'Parent', parent),
    toggle(2, 'child', 'Child', child, parent ? null : 'Enable parent.'),
    { handle: 3, key: 'theme', kind: 'choice', label: 'Theme', value: theme, disabledReason: null,
      options: [named('', 1, 'Off'), named('dashboard', 2, 'Dashboard')] },
  ])
  const writes: string[] = []
  const write = async (item: ReturnType<typeof settingsItems>[number], value: boolean | number | string) => {
    assert.equal(item.disabledReason, null)
    writes.push(item.key)
    if (item.key === 'parent') parent = value === true
    if (item.key === 'child') child = value === true
    if (item.key === 'theme') theme = String(value)
    return readCatalog()
  }
  const original = { ...backup, values: snapshotSettings(readCatalog()) }
  const goal = { ...backup, values: { parent: true, child: true, theme: 'dashboard', obsolete: false } }
  assert.deepEqual(parseDisplayBackup(serializeDisplayBackup(goal)), goal)
  assert.deepEqual(await restoreSettings(goal, readCatalog(), write, () => {}), { restored: 3, skipped: 1 })
  assert.deepEqual(writes.splice(0), ['theme', 'parent', 'child'])
  assert.deepEqual(await restoreSettings(original, readCatalog(), write, () => {}), { restored: 3, skipped: 0 })
  assert.deepEqual(writes, ['theme', 'child', 'parent'])
  assert.deepEqual(snapshotSettings(readCatalog()), original.values)
})

test('retains independent recovery copies and interrupted restores across phone reloads', () => {
  const library = {
    saved: [{ id: 'original', backup }, { id: 'new', backup: { ...backup, values: { BPThemePack: 'dashboard' } } }],
    recoveries: [
      { device: 'paired-3x', backup: { ...backup, values: { BPShowConfidenceBall: false } }, target: 'original' },
      { device: 'paired-four', backup: { ...backup, values: { BPThemePack: '' } }, target: 'new' },
      { device: 'previous-pairing', backup },
    ],
  }
  assert.deepEqual(parseBackupLibrary(serializeBackupLibrary(library)), library)
})

test('migrates the former recovery copy with explicit, inferred, or unknown ownership', () => {
  const recovery = { ...backup, values: { BPShowConfidenceBall: false } }
  const previous = {
    saved: [{ id: 'original', file: serializeDisplayBackup(backup) }],
    recovery: serializeDisplayBackup(recovery),
  }
  const read = (extra: object) => parseBackupLibrary(JSON.stringify({ ...previous, ...extra })).recoveries
  const interrupted = { id: 'original', device: 'paired-comma' }
  assert.deepEqual(read({ interrupted }), [{ device: 'paired-comma', backup: recovery, target: 'original' }])
  assert.deepEqual(read({ recoveryDevice: 'paired-comma', interrupted }), read({ interrupted }))
  assert.deepEqual(read({ recoveryDevice: 'paired-comma' }), [{ device: 'paired-comma', backup: recovery }])
  assert.deepEqual(read({ recoveryDevice: 'previous-pairing', interrupted }), [{ device: 'previous-pairing', backup: recovery }])
  assert.deepEqual(read({}), [{ device: null, backup: recovery }])
})

test('detects a later write that changes an already-confirmed value', async () => {
  const catalog = catalogOf([toggle(1, 'parent', 'Parent', false), toggle(2, 'child', 'Child', true)])
  await assert.rejects(restoreSettings({ ...backup, values: { parent: true, child: true } }, catalog, async () => {
    const result = structuredClone(catalog)
    const [parent, child] = settingsItems(result)
    parent.value = true
    child.value = false
    return result
  }, () => {}), /did not retain child/)
})

test('pauses before overwriting a pending value that changed during a restore', async () => {
  const catalog = catalogOf([
    { handle: 3, key: 'brightness', kind: 'buttons', label: 'Brightness', value: 1, disabledReason: null,
      options: [{ value: 1, wire: 1, label: 'Low' }, { value: 2, wire: 2, label: 'Medium' }, { value: 3, wire: 3, label: 'High' }] },
    toggle(5, 'theme', 'Theme', false),
  ])
  const writes: string[] = []
  const goal = { ...backup, values: { brightness: 3, theme: true } }
  await assert.rejects(restoreSettings(goal, catalog, async item => {
    writes.push(item.key)
    const result = structuredClone(catalog)
    const [brightness, theme] = settingsItems(result)
    brightness.value = 2
    theme.value = true
    return result
  }, () => {}), /Brightness changed during the restore/)
  assert.deepEqual(writes, ['theme'])
})

test('requires a fresh restore confirmation if a reviewed value changes', () => {
  const catalog = catalogOf([toggle(5, 'BPShowConfidenceBall', 'Confidence', false), toggle(8, 'other', 'Other', false)])
  const actual = structuredClone(catalog)
  settingsItems(actual)[1].value = true
  assert.equal(restoreReviewMatches(backup, catalog, actual), true)
  settingsItems(actual)[0].value = true
  assert.equal(restoreReviewMatches(backup, catalog, actual), false)
})

test('custom colors round-trip with backups and require a target that takes custom colors', async () => {
  const color = (value: string, customColor?: number) => ({ handle: 18, key: 'CustomModelPathColor', kind: 'choice', label: 'Path color', value,
    disabledReason: null, options: [named('Stock', 1, 'Stock')], ...(customColor === undefined ? {} : { customColor }) })
  const catalog = catalogOf([color('#3D0000', 61)])
  const item = settingsItems(catalog)[0]
  assert.equal(customColorArgument(item, '#3D0000'), 0x3d0000)
  assert.equal(customColorArgument(item, '#3C3C3C'), undefined)
  const file = parseDisplayBackup(serializeDisplayBackup({ ...backup, values: snapshotSettings(catalog) }))
  assert.equal(file.values.CustomModelPathColor, '#3D0000')
  assert.deepEqual(await restoreSettings(file, catalogOf([color('Stock', 61)]), async () => catalog, () => {}), { restored: 1, skipped: 0 })
  assert.equal(reviewDisplayBackup(file, catalogOf([color('Stock')])).items[0].state, 'incompatible')
})

test('restores an inactive device preference and skips controls blocked by the vehicle', async () => {
  const catalog = catalogOf([
    toggle(8, 'BPShowMadsBeam', 'Beam', false, 'Enable confidence first.', { restorable: true }),
    toggle(15, 'FordPrefHybridPowerFlow', 'Hybrid', false, 'Unavailable on the last connected vehicle.'),
  ], { restoreInactive: true })
  const saved = { ...backup, values: { BPShowMadsBeam: true, FordPrefHybridPowerFlow: true } }
  assert.deepEqual(reviewDisplayBackup(saved, catalog).items.map(item => item.state), ['inactive', 'incompatible'])
  const result = await restoreSettings(saved, catalog, async (item, value) => {
    assert.equal(item.key, 'BPShowMadsBeam')
    const next = structuredClone(catalog)
    Object.assign(settingsItems(next)[0], { value })
    return next
  }, () => {})
  assert.deepEqual(result, { restored: 1, skipped: 1 })
})

test('backups keep typed text and leave out read-only settings', () => {
  const catalog = catalogOf([
    { handle: 1, key: 'GsmApn', kind: 'text', format: 'string', label: 'APN', value: 'internet', disabledReason: null },
    { handle: 2, key: 'CarPlatformBundle', kind: 'text', format: 'json', label: 'Car', value: '{}', disabledReason: 'Read only', readOnly: true },
    { handle: 3, key: 'Long', kind: 'text', format: 'string', label: 'Long', value: 'x'.repeat(600), disabledReason: null },
  ])
  const values = snapshotSettings(catalog)
  assert.deepEqual(values, { GsmApn: 'internet' })
  assert.deepEqual(parseDisplayBackup(serializeDisplayBackup({ ...backup, values })).values, values)
})
