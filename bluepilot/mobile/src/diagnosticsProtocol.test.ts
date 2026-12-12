import assert from 'node:assert/strict'
import test from 'node:test'
import { gcm } from '@noble/ciphers/aes.js'
import { actionArgument, DIAGNOSTICS, OLDER_COMMA, openWifiReply, parseActionResult, parseArmed, parseHealth, parseLogPage, parseLogSources, parseParamsPage, parseWifiGrant } from './diagnosticsProtocol.ts'

test('diagnostics commands sit after the settings commands and before the byte limit', () => {
  const codes = Object.values(DIAGNOSTICS)
  assert.deepEqual(codes, [80, 81, 82, 83, 84, 85, 86, 87, 88])
  assert.ok(codes.every(code => code > 76 && code < 256))
})

test('log lists and pages are validated', () => {
  assert.deepEqual(parseLogSources({ revision: 1, sources: [{ id: 'manager', label: 'Manager output', group: 'live', follow: true }] }),
    [{ id: 'manager', label: 'Manager output', group: 'live', follow: true }])
  assert.throws(() => parseLogSources({ revision: 2, sources: [] }))
  assert.throws(() => parseLogSources({ revision: 1, sources: [{ id: 'x', label: 'x', group: 'elsewhere', follow: true }] }))
  const page = parseLogPage({ source: 'swaglog', lines: [[1.5, 'W', 'hot'], [null, null, 'plain']], link: 'ble', more: true, skipped: 3 })
  assert.deepEqual(page, { source: 'swaglog', lines: [{ time: 1.5, level: 'W', text: 'hot' }, { time: null, level: null, text: 'plain' }],
    link: 'ble', more: true, older: false, skipped: 3 })
  assert.throws(() => parseLogPage({ source: 'x', lines: [[1, 'Q', 'bad level']], link: 'ble' }))
  assert.throws(() => parseLogPage({ source: 'x', lines: [], link: 'usb' }))
  assert.equal(parseLogPage({ source: null, lines: [], link: 'wifi', error: 'gone' }).error, 'gone')
})

test('health, params and actions are validated', () => {
  const health = parseHealth({ revision: 1, offroad: true, processes: [], pandas: [], network: { wifi: 'connected' }, storage: [], versions: {},
    actions: { restart_openpilot: null, restart_ui: 'reason', reboot: null, clear_crashes: 'none' } })
  assert.equal(health.actions.restart_ui, 'reason')
  assert.throws(() => parseHealth({ revision: 1, offroad: true, processes: [], pandas: [], network: {}, storage: [], versions: {}, actions: { reboot: 3 } }))
  const params = parseParamsPage({ revision: 1, total: 3, offset: 0, nextOffset: null,
    params: [{ key: 'DongleId', hidden: true }, { key: 'Blob', bytes: 12 }, { key: 'Speed', value: '1' }] })
  assert.deepEqual(params.params, [{ key: 'DongleId', hidden: true }, { key: 'Blob', bytes: 12 }, { key: 'Speed', value: '1' }])
  assert.deepEqual(parseArmed({ action: 'reboot', token: 5, expiresIn: 20 }), { action: 'reboot', token: 5, expiresIn: 20 })
  assert.deepEqual(parseArmed({ action: 'restart_ui', error: 'no' }), { action: 'restart_ui', error: 'no' })
  assert.throws(() => parseArmed({ action: 'reboot', token: 2 ** 24, expiresIn: 20 }))
  assert.throws(() => parseArmed({ action: 'format', token: 1, expiresIn: 20 }))
  assert.deepEqual(parseActionResult({ action: 'reboot', done: true, detail: 'ok' }), { action: 'reboot', done: true, detail: 'ok' })
})

test('a Wi-Fi grant needs a local address and full-length keys', () => {
  const key = 'a'.repeat(64)
  assert.equal(parseWifiGrant({ address: null }), null)
  assert.deepEqual(parseWifiGrant({ address: 'http://192.168.1.5:41234', proofKey: key, token: key, key }),
    { address: 'http://192.168.1.5:41234', proofKey: key, token: key, key })
  assert.throws(() => parseWifiGrant({ address: 'https://evil.example/x?y', proofKey: key, token: key, key }))
  assert.throws(() => parseWifiGrant({ address: 'http://10.0.0.2:1', proofKey: 'short', token: key, key }))
})

test('a Wi-Fi reply opens only with its key and the logs label', () => {
  const key = new Uint8Array(32).fill(7)
  const nonce = new Uint8Array(12).fill(1)
  const hex = (bytes: Uint8Array) => Array.from(bytes, byte => byte.toString(16).padStart(2, '0')).join('')
  const sealed = gcm(key, nonce, new TextEncoder().encode('BluePilot Companion logs')).encrypt(new TextEncoder().encode('{"ok":1}'))
  const reply = { nonce: hex(nonce), data: btoa(String.fromCharCode(...sealed)) }
  assert.deepEqual(openWifiReply(hex(key), reply), { ok: 1 })
  assert.throws(() => openWifiReply('08'.repeat(32), reply))
  const relabeled = gcm(key, nonce, new TextEncoder().encode('BluePilot Companion v2')).encrypt(new TextEncoder().encode('{}'))
  assert.throws(() => openWifiReply(hex(key), { nonce: hex(nonce), data: btoa(String.fromCharCode(...relabeled)) }))
  assert.throws(() => openWifiReply(hex(key), { nonce: 'xyz', data: '' }))
})

test('an older comma without process restarts or vehicle data still parses', () => {
  const health = parseHealth({ revision: 1, offroad: true, processes: [], pandas: [], network: { wifi: 'connected' }, storage: [], versions: {},
    actions: { restart_openpilot: null, restart_ui: 'no', reboot: null, clear_crashes: null } })
  assert.equal(health.actions.restart_process, OLDER_COMMA)
  assert.deepEqual([health.restartable, health.vehicle, health.calibration, health.learned, health.model], [[], null, null, null, null])
})

test('restart_process carries the process index above the action number', () => {
  assert.equal(actionArgument('reboot'), 3)
  assert.equal(actionArgument('reboot', 4), 3, 'only restart_process takes an index')
  assert.equal(actionArgument('restart_process', 0), 5 | 1 << 8)
  assert.deepEqual(parseArmed({ action: 'restart_process', token: 9, expiresIn: 20, process: 'ui' }),
    { action: 'restart_process', token: 9, expiresIn: 20, process: 'ui' })
})
