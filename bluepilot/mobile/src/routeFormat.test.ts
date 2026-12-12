import assert from 'node:assert/strict'
import { test } from 'node:test'
import { durationLabel, groupByDay, parseTime, plural } from './routeFormat.ts'

const now = new Date(2026, 4, 26, 18, 0).getTime()

test('groups drives under today, yesterday, and named days in list order', () => {
  const drives = [
    { name: 'a', time: new Date(2026, 4, 26, 8, 14).getTime() },
    { name: 'b', time: new Date(2026, 4, 26, 7, 2).getTime() },
    { name: 'c', time: new Date(2026, 4, 25, 17, 32).getTime() },
    { name: 'd', time: null },
    { name: 'e', time: new Date(2025, 11, 30, 9, 0).getTime() },
  ]
  const groups = groupByDay(drives, drive => drive.time, now, 'en-US')
  assert.deepEqual(groups.map(group => group.title), ['Today', 'Yesterday', 'Tuesday, December 30, 2025', 'Date unavailable'])
  assert.deepEqual(groups[0].items.map(drive => drive.name), ['a', 'b'])
  assert.deepEqual(groups.at(-1)?.items.map(drive => drive.name), ['d'])
})

test('names earlier days of the current year without the year', () => {
  const [group] = groupByDay([{ time: new Date(2026, 4, 23, 11, 47).getTime() }], drive => drive.time, now, 'en-US')
  assert.equal(group.title, 'Saturday, May 23')
})

test('formats compact durations and counts', () => {
  assert.equal(durationLabel(0), '')
  assert.equal(durationLabel(42), '42 s')
  assert.equal(durationLabel(340), '6 min')
  assert.equal(durationLabel(3900), '1 h 05 min')
  assert.equal(durationLabel(42, true), '42s')
  assert.equal(durationLabel(340, true), '6m')
  assert.equal(durationLabel(4320, true), '1h 12m')
  assert.equal(plural(1, 'clip'), '1 clip')
  assert.equal(plural(3, 'copy', 'copies'), '3 copies')
  assert.equal(parseTime('not a date'), null)
})
