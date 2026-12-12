import assert from 'node:assert/strict'
import test from 'node:test'
import { redactLog } from './logRedaction.ts'
import { ansiRuns, appendPage, emptyBuffer, exportLines, filterLines, followDelay, lineAtTime, matchRanges, prependPage, stripAnsi } from './logBuffer.ts'
import type { LogLine } from './diagnosticsProtocol.ts'

const line = (text: string, level: LogLine['level'] = 'I', time: number | null = 100): LogLine => ({ text, level, time })

test('the phone redacts the same values the comma does', () => {
  const cases: Record<string, string> = {
    '{"latitude": 12.345678, "longitude": -45.678901}': '{"latitude": <location>, "longitude": <location>}',
    'fix at 12.345678, -45.678901 ok': 'fix at <location> ok',
    'VIN 1ABCD23EFGH456789': 'VIN <vin>',
    'up 0123456789abcdef|2026-01-01--10-00-00': 'up <dongle-id>|2026-01-01--10-00-00',
    'dongle_id: 0123456789abcdef': 'dongle_id: <dongle-id>',
    'ssid="Cafe"': 'ssid=<wifi-name>',
    'mac 00:11:22:aa:bb:cc': 'mac <mac>',
    'Authorization: Bearer abc.def': 'Authorization: Bearer <secret>',
    'commit 0123456789abcdef0123': 'commit 0123456789abcdef0123',
    'cpu 42.5 temp 61.25': 'cpu 42.5 temp 61.25',
  }
  for (const [raw, expected] of Object.entries(cases)) assert.equal(redactLog(raw), expected, raw)
})

test('buffers keep the newest lines, mark skipped output and page back', () => {
  let buffer = appendPage(emptyBuffer(), { lines: [line('a'), line('b')], skipped: 0 }, 3)
  buffer = appendPage(buffer, { lines: [line('c')], skipped: 40 }, 3)
  assert.deepEqual(buffer.lines.map(entry => entry.text), ['b', '… 40 skipped to catch up …', 'c'])
  assert.equal(buffer.dropped, 1)
  assert.equal(new Set(buffer.lines.map(entry => entry.id)).size, 3)
  const full = prependPage(buffer, [line('z')], 3)
  assert.equal(full.lines.length, 3, 'a full buffer takes no older lines')
  const room = prependPage(appendPage(emptyBuffer(), { lines: [line('m')], skipped: 0 }), [line('k'), line('l')])
  assert.deepEqual(room.lines.map(entry => entry.text), ['k', 'l', 'm'])
})

test('level filters apply to structured lines and search ignores color codes', () => {
  const buffer = appendPage(emptyBuffer(), { lines: [line('boot', 'D'), line('\x1b[31mfault\x1b[0m', 'E'), line('plain', null)], skipped: 0 })
  assert.deepEqual(filterLines(buffer.lines, { levels: new Set(['E']), search: '' }).map(entry => entry.level), ['E', null])
  assert.deepEqual(filterLines(buffer.lines, { levels: new Set(['D', 'E']), search: 'FAULT' }).map(entry => entry.level), ['E'])
  assert.deepEqual(matchRanges('Fault fault', 'fault'), [[0, 5], [6, 11]])
  assert.deepEqual(matchRanges('x', ' '), [])
})

test('jump to time finds the first line at or after it', () => {
  const buffer = appendPage(emptyBuffer(), { lines: [line('a', 'I', 10), line('b', 'I', null), line('c', 'I', 30)], skipped: 0 })
  assert.equal(lineAtTime(buffer.lines, 20)?.text, 'c')
  assert.equal(lineAtTime(buffer.lines, 5)?.text, 'a')
  assert.equal(lineAtTime(buffer.lines, 99)?.text, 'c', 'past the end shows the last timed line')
})

test('manager colors become styled runs and exports are plain and redacted', () => {
  assert.deepEqual(ansiRuns('\x1b[1;31mERR\x1b[0m ok'), [{ text: 'ERR', color: 'red', bold: true }, { text: ' ok', color: null, bold: false }])
  assert.equal(stripAnsi('\x1b[32mgreen\x1b[0m'), 'green')
  const text = exportLines([line('at 12.345678, -45.678901', 'W', 0)], 'swaglog')
  assert.match(text, /1970-01-01 00:00:00\.000 W at <location>$/)
  assert.match(text, /redacted/)
})

test('follow polls at once while the comma has more, slower over Bluetooth', () => {
  assert.equal(followDelay({ more: true, link: 'ble' }), 0)
  assert.ok(followDelay({ more: false, link: 'ble' }) > followDelay({ more: false, link: 'wifi' }))
})
