import assert from 'node:assert/strict'
import test from 'node:test'
import { consoleShellOpen, setConsoleShellOpen, watchConsoleShell } from './consoleShell.ts'

test('watchers hear a shell open and close, once per change', () => {
  const seen: boolean[] = []
  const stop = watchConsoleShell(value => seen.push(value))
  setConsoleShellOpen(true)
  setConsoleShellOpen(true)
  assert.equal(consoleShellOpen(), true)
  setConsoleShellOpen(false)
  stop()
  setConsoleShellOpen(true)
  setConsoleShellOpen(false)
  assert.deepEqual(seen, [true, false])
})
