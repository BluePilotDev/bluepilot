import assert from 'node:assert/strict'
import { test } from 'node:test'
import { moveHistory, openScreen, startHistory } from './navigation.ts'

test('native back and forward can restore the same tabs and panels', () => {
  let history = startHistory()
  assert.equal(moveHistory(history, -1), history)
  history = openScreen(history, { tool: 'models' })
  history = openScreen(history, { tab: 'settings' })
  history = openScreen(history, { settings: 'backups' })
  history = moveHistory(history, -1)
  assert.equal(history.entries[history.index].settings, 'display')
  history = moveHistory(history, -1)
  assert.equal(history.entries[history.index].tool, 'models')
  history = moveHistory(history, 1)
  assert.equal(history.entries[history.index].tab, 'settings')
  history = moveHistory(history, 1)
  assert.equal(history.entries[history.index].settings, 'backups')
  assert.equal(moveHistory(history, 1), history)
})

test('a parent screen uses the same history and a different choice discards forward history', () => {
  let history = openScreen(startHistory(), { tool: 'diagnostics' })
  history = openScreen(history, { tool: null }, true)
  assert.equal(history.entries[history.index].tool, null)
  assert.equal(moveHistory(history, 1).entries[1].tool, 'diagnostics')
  history = openScreen(history, { tool: 'models' })
  assert.equal(history.entries[history.index].tool, 'models')
  assert.equal(history.entries.length, 2)
  assert.equal(moveHistory(history, 1), history)
})

test('settings panels and sub-panels are screens in the same history', () => {
  let history = openScreen(startHistory(), { tab: 'settings' })
  history = openScreen(history, { settingsPanel: 'steering' })
  history = openScreen(history, { settingsSub: 'mads_settings' })
  assert.equal(history.entries[history.index].settingsSub, 'mads_settings')
  history = openScreen(history, { settingsSub: null }, true)
  assert.equal(history.entries[history.index].settingsPanel, 'steering')
  assert.equal(history.entries[history.index].settingsSub, null)
  history = openScreen(history, { settingsPanel: null }, true)
  assert.equal(history.entries[history.index].settingsPanel, null)
  assert.equal(moveHistory(history, 1).entries[moveHistory(history, 1).index].settingsPanel, 'steering')
})
