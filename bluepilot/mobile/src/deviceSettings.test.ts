import assert from 'node:assert/strict'
import test from 'node:test'
import {
  allowsSettingValue, canRestoreInactive, CUSTOM_COLOR, customColorArgument, formatSettingValue, mergeDrivingState, mergeSettingsState, numberSteps,
  parseDrivingSettings, SettingRefused, drivingWrite, LIVE_WRITE, LIVE_WRITE_CONFIRMED,
  numberValue, parseSettings, parseSettingsIndex, parseSettingsPanel, parseTextValue, RESTORE, searchSettings, settingsItems, settingsWrite,
  subPanelOpen, TEXT, WRITE,
} from './deviceSettings.ts'

const toggle = { handle: 0x10a0b1, key: 'Mads', label: 'Enable MADS', description: 'Steering assist without cruise.',
  disabledReason: null, kind: 'toggle', value: true, driving: true }
const choice = { handle: 0x2001, key: 'BPThemePack', label: 'Theme', disabledReason: null, kind: 'choice', value: '',
  options: [{ wire: 1 << 30 | 7, value: '', label: 'Off' }, { wire: 1 << 30 | 99, value: 'dashboard', label: 'Dashboard' }] }
const number = { handle: 0x3001, key: 'CameraOffset', label: 'Camera offset', disabledReason: null, kind: 'number',
  value: 0.04, min: -0.3, max: 0.3, step: 0.01, unit: 'm' }
const child = { handle: 0x4001, key: 'MadsSteeringMode', label: 'Steering mode', disabledReason: null, kind: 'buttons', value: 0,
  parent: toggle.handle, options: [{ wire: 0, value: 0, label: 'Remain active' }, { wire: 1, value: 1, label: 'Pause' }] }

const document = (overrides: Record<string, unknown> = {}) => ({
  revision: 2, compactWrites: true, restoreInactive: true, writeRevision: 4,
  panels: [
    { id: 'steering', label: 'Steering', icon: 'steering', description: 'Lateral control', count: 9, sections: [
      { id: 'mads', title: 'MADS', items: [toggle, { kind: 'unrecognized' }],
        subPanels: [{ id: 'mads_settings', label: 'MADS settings', items: [child], trigger: { handle: toggle.handle, equals: true },
          reason: 'Enable MADS first.' }] },
      { id: 'tuning', title: 'Tuning', items: [number], subPanels: [] },
    ] },
    { id: 'visuals', label: 'Visuals', icon: 'eye', description: 'Onroad display', count: 1, sections: [
      { id: 'theme', title: 'Theme', items: [choice], subPanels: [] },
    ] },
    { id: 'empty', label: 'Empty', icon: 'gear', description: '', count: 0, sections: [] },
  ],
  ...overrides,
})

test('assembles panels, sections and sub-panels from the comma and counts their items', () => {
  const catalog = parseSettings(document())
  assert.deepEqual(catalog.panels.map(panel => [panel.id, panel.count]), [['steering', 3], ['visuals', 1]])
  assert.deepEqual(settingsItems(catalog).map(item => item.key), ['Mads', 'MadsSteeringMode', 'CameraOffset', 'BPThemePack'])
  const [mads] = catalog.panels[0].sections
  assert.equal(mads.subPanels[0].items[0].parent, toggle.handle)
  assert.equal(settingsItems(catalog)[0].driving, true)
  assert.equal(subPanelOpen(catalog, mads.subPanels[0]), true)
  const off = parseSettings(document({ panels: [{ ...document().panels[0], sections: [{ ...document().panels[0].sections[0],
    items: [{ ...toggle, value: false }] }] }] }))
  assert.equal(subPanelOpen(off, off.panels[0].sections[0].subPanels[0]), false)
})

test('reports version skew in both directions and rejects conflicting identifiers', () => {
  assert.throws(() => parseSettings({ ...document(), revision: 1 }), /Update BluePilot on the comma/)
  assert.throws(() => parseSettings({ ...document(), revision: 3 }), /newer Companion/)
  const twice = document({ panels: [{ ...document().panels[0], sections: [{ id: 's', title: 'S', items: [toggle, { ...toggle, key: 'Other' }] }] }] })
  assert.throws(() => parseSettings(twice), /identifiers/)
  assert.throws(() => parseSettings(document({ panels: [{ ...document().panels[1], sections: [{ id: 's', title: 'S',
    items: [{ ...choice, options: [choice.options[0], { ...choice.options[1], wire: choice.options[0].wire }] }] }] }] })), /option/)
})

test('reads the panel index and checks each panel document against it', () => {
  const index = parseSettingsIndex({ ...document(), panels: document().panels.map(({ sections: _, ...panel }) => panel) })
  assert.equal(index.writeRevision, 4)
  assert.deepEqual(index.panels.map(panel => panel.id), ['steering', 'visuals', 'empty'])
  assert.equal(parseSettingsPanel({ revision: 2, panel: 'visuals', sections: [] }, 'visuals') instanceof Array, true)
  assert.throws(() => parseSettingsPanel({ revision: 2, panel: 'steering', sections: [] }, 'visuals'), /changed its settings/)
})

test('encodes writes as the handle and a signed 4-byte value', () => {
  const catalog = parseSettings(document())
  const [mads, mode, offset, theme] = settingsItems(catalog)
  const decode = (write: ReturnType<typeof settingsWrite>) =>
    [write.operation, write.handle, new DataView(write.payload.buffer).getInt32(0)]
  assert.deepEqual(decode(settingsWrite(mads, false)), [WRITE, 0x10a0b1, 0])
  assert.deepEqual(decode(settingsWrite(theme, 'dashboard')), [WRITE, 0x2001, 1 << 30 | 99])
  assert.deepEqual(decode(settingsWrite(offset, -0.3)), [WRITE, 0x3001, 0])
  assert.deepEqual(decode(settingsWrite(offset, 0.3)), [WRITE, 0x3001, 60])
  assert.deepEqual(decode(settingsWrite(mode, 1)), [WRITE, 0x4001, 1])
  assert.throws(() => settingsWrite(offset, 0.305), /unavailable/)
  assert.throws(() => settingsWrite(theme, 'missing'), /unavailable/)
  assert.throws(() => settingsWrite({ ...mads, disabledReason: 'Park the car first.' }, false), /Park the car/)
  assert.throws(() => settingsWrite({ ...mads, readOnly: true }, false), /unavailable/)
  assert.equal(allowsSettingValue({ ...theme, disabledReason: 'Device policy' }, ''), false)
})

test('restores an inactive dependent value only when the comma marks it restorable', () => {
  const catalog = parseSettings(document())
  const mode = { ...settingsItems(catalog)[1], disabledReason: 'Enable MADS first.' }
  assert.equal(canRestoreInactive(catalog, mode), false)
  assert.equal(canRestoreInactive(catalog, { ...mode, restorable: true }), true)
  assert.equal(settingsWrite({ ...mode, restorable: true }, 1, true).operation, RESTORE)
  assert.equal(canRestoreInactive({ ...catalog, restoreInactive: false }, { ...mode, restorable: true }), false)
})

test('number settings step from the minimum and format with their units', () => {
  const offset = settingsItems(parseSettings(document()))[2]
  assert.equal(offset.kind, 'number')
  if (offset.kind !== 'number') return
  assert.equal(numberSteps(offset, 0.04), 34)
  assert.equal(numberValue(offset, 34), 0.04)
  assert.equal(numberSteps(offset, 0.4), undefined)
  assert.equal(formatSettingValue(offset, 0.04), '0.04 m')
  assert.throws(() => parseSettings(document({ panels: [{ ...document().panels[0], sections: [{ id: 's', title: 'S',
    items: [{ ...number, step: 0 }] }] }] })), /range/)
})

test('custom path colors need the minimum channel the comma advertises', () => {
  const color = { ...choice, key: 'CustomModelPathColor', handle: 0x5001, customColor: 61,
    options: [{ wire: 1 << 30 | 1, value: 'Stock', label: 'Stock' }], value: 'Stock' }
  const [item] = settingsItems(parseSettings(document({ panels: [{ ...document().panels[1], sections: [{ id: 's', title: 'S', items: [color] }] }] })))
  assert.equal(customColorArgument(item, '#3D0000'), 0x3d0000)
  assert.equal(customColorArgument(item, '#3C3C3C'), undefined)
  assert.equal(settingsWrite(item, '#3D0000').operation, CUSTOM_COLOR)
  assert.equal(formatSettingValue(item, '#3d0000'), 'Custom #3D0000')
})

test('merges a values readback and rejects one that omits a setting', () => {
  const catalog = parseSettings(document())
  const rows = settingsItems(catalog).map(item => [item.handle, item.value, null])
  rows[0] = [toggle.handle, false, null]
  rows[1] = [child.handle, 0, 'Enable MADS first.', 1]
  const merged = mergeSettingsState(catalog, { writeRevision: 5, values: rows })
  const [mads, mode] = settingsItems(merged)
  assert.equal(merged.writeRevision, 5)
  assert.equal(mads.value, false)
  assert.equal(mode.disabledReason, 'Enable MADS first.')
  assert.equal(mode.restorable, true)
  assert.throws(() => mergeSettingsState(catalog, { writeRevision: 5, values: rows.slice(1) }), /missing/)
  assert.throws(() => mergeSettingsState(catalog, { writeRevision: 5, values: [[toggle.handle, 3, null], ...rows.slice(1)] }), /Invalid/)
})

test('search matches every word across panel, section, label, description and key', () => {
  const catalog = parseSettings(document())
  assert.deepEqual(searchSettings(catalog, 'steering cruise').map(match => match.item.key), ['Mads'])
  assert.deepEqual(searchSettings(catalog, 'MADS pause').map(match => match.item.key), [])
  assert.deepEqual(searchSettings(catalog, 'mads settings').map(match => [match.item.key, match.sub?.id]),
    [['MadsSteeringMode', 'mads_settings']])
  assert.deepEqual(searchSettings(catalog, 'themepack').map(match => match.panel.id), ['visuals'])
  assert.deepEqual(searchSettings(catalog, '  '), [])
})

test('typed settings parse by format, write their text with command 76, and show JSON read only', () => {
  const entries = [
    { handle: 0x6001, key: 'GsmApn', label: 'Gsm Apn', disabledReason: null, kind: 'text', format: 'string', value: '' },
    { handle: 0x6002, key: 'MaxTimeOffroad', label: 'Max Time Offroad', disabledReason: null, kind: 'text', format: 'int', value: 1800 },
    { handle: 0x6003, key: 'Factor', label: 'Factor', disabledReason: null, kind: 'text', format: 'float', value: 1.5 },
    { handle: 0x6004, key: 'CarPlatformBundle', label: 'Car', disabledReason: 'Change this setting on the comma.', readOnly: true,
      kind: 'text', format: 'json', value: '{"platform":"X"}' },
    { handle: 0x6005, key: 'Future', label: 'Future', disabledReason: null, kind: 'text', format: 'bytes', value: '' },
  ]
  const catalog = parseSettings(document({ panels: [{ id: 'more', label: 'More settings', icon: 'more', description: '', count: 5,
    sections: [{ id: 'other', title: 'Other', items: entries }] }] }))
  const [apn, port, factor, bundle] = settingsItems(catalog)
  assert.equal(settingsItems(catalog).length, 4)  // an unknown format is skipped
  assert.equal(bundle.readOnly, true)
  if (apn.kind !== 'text' || port.kind !== 'text' || factor.kind !== 'text') throw new Error('expected text settings')
  assert.equal(parseTextValue(port, ' 8090 '), 8090)
  assert.equal(parseTextValue(port, '80.5'), undefined)
  assert.equal(parseTextValue(port, '3000000000'), undefined)
  assert.equal(parseTextValue(factor, '-0.25'), -0.25)
  assert.equal(parseTextValue(factor, ''), undefined)
  assert.equal(parseTextValue(apn, 'internet'), 'internet')
  assert.equal(parseTextValue(apn, 'a\nb'), undefined)
  assert.equal(parseTextValue(apn, 'é'.repeat(201)), undefined)  // 402 bytes
  const write = settingsWrite(port, 8090)
  assert.equal(write.operation, TEXT)
  assert.equal(new TextDecoder().decode(write.payload), '8090')
  assert.equal(new TextDecoder().decode(settingsWrite(apn, 'internet').payload), 'internet')
  assert.throws(() => settingsWrite(bundle, '{}'))
  assert.equal(formatSettingValue(apn, ''), 'Not set')
  assert.throws(() => parseSettings(document({ panels: [{ id: 'more', label: 'More', icon: 'more', description: '', count: 1,
    sections: [{ id: 'other', title: 'Other', items: [{ ...entries[1], value: 1.5 }] }] }] })), /setting value/)
})

test('reads the driving settings list and applies a write reply to every listed setting', () => {
  const text = { handle: 0x5001, key: 'GithubUsername', label: 'GitHub user', disabledReason: null, kind: 'text', format: 'string', value: '' }
  const settings = parseDrivingSettings({ revision: 1, items: [
    { ...toggle, group: 'Steering' }, { ...number, group: 'Models' }, { ...text, group: 'Device' },
  ], parked: [{ handle: 0x6001, label: 'Always-on driver monitoring', group: 'Toggles' }] })
  assert.deepEqual(settings.items.map(item => [item.key, item.group]), [['Mads', 'Steering'], ['CameraOffset', 'Models']])
  assert.deepEqual(settings.parked, [{ handle: 0x6001, label: 'Always-on driver monitoring', group: 'Toggles' }])
  assert.throws(() => parseDrivingSettings({ revision: 2, items: [] }), /newer Companion app/)
  assert.throws(() => parseDrivingSettings({ revision: 1, items: [{ ...toggle, group: 'Steering' }],
    parked: [{ handle: toggle.handle, label: 'Again', group: 'Steering' }] }), /identifiers/)

  const updated = mergeDrivingState(settings, { rows: [[toggle.handle, false, null], [number.handle, 0.1, 'Enable it first.']] })
  assert.deepEqual(updated.items.map(item => [item.value, item.disabledReason]), [[false, null], [0.1, 'Enable it first.']])
  assert.equal(updated.items[1].group, 'Models')
  assert.throws(() => mergeDrivingState(settings, { rows: [[toggle.handle, false, null]] }), /missing/)
  assert.throws(() => mergeDrivingState(settings, { error: 'Park the comma before changing this setting.' }),
    (error: unknown) => error instanceof SettingRefused && /Park the comma/.test(error.message))
})

test('a setting marked confirm goes to the comma only as a confirmed write', () => {
  const settings = parseDrivingSettings({ revision: 1, items: [
    { ...toggle, group: 'Steering', confirm: true }, { ...choice, group: 'Visuals' },
  ] })
  const [dangerous, display] = settings.items
  assert.equal(dangerous.confirm, true)
  assert.equal(display.confirm, undefined)
  assert.throws(() => drivingWrite(dangerous, false, false), /Confirm this change/)
  const confirmed = drivingWrite(dangerous, false, true)
  assert.equal(confirmed.operation, LIVE_WRITE_CONFIRMED)
  assert.equal(confirmed.handle, toggle.handle)
  assert.deepEqual([...confirmed.payload], [0, 0, 0, 0])
  assert.equal(drivingWrite(display, 'dashboard', false).operation, LIVE_WRITE)
})
