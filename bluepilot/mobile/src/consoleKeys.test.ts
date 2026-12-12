import assert from 'node:assert/strict'
import test from 'node:test'
import { clampFontSize, keySequence, pinchFontSize, withControl } from './consoleKeys.ts'

test('key bar keys send terminal sequences and follow cursor-key mode', () => {
  assert.equal(keySequence('esc'), '\x1b')
  assert.equal(keySequence('tab'), '\t')
  assert.equal(keySequence('up'), '\x1b[A')
  assert.equal(keySequence('up', true), '\x1bOA')
  assert.equal(keySequence('left'), '\x1b[D')
  assert.equal(keySequence('pipe'), '|')
  assert.equal(keySequence('tilde'), '~')
  assert.equal(keySequence('slash'), '/')
})

test('Ctrl turns the next typed character into its control code', () => {
  assert.equal(withControl('c'), '\x03')
  assert.equal(withControl('C'), '\x03')
  assert.equal(withControl('d'), '\x04')
  assert.equal(withControl('['), '\x1b')
  assert.equal(withControl('?'), '\x7f')
  assert.equal(withControl(' '), '\x00')
  assert.equal(withControl('1'), '1')
  assert.equal(withControl('ls'), 'ls', 'pasted text is not changed')
})

test('font size stays readable when set or pinched', () => {
  assert.equal(clampFontSize(3), 9)
  assert.equal(clampFontSize(40), 24)
  assert.equal(clampFontSize(Number.NaN), 13)
  assert.equal(pinchFontSize(12, 100, 150), 18)
  assert.equal(pinchFontSize(12, 100, 10), 9)
  assert.equal(pinchFontSize(12, 0, 50), 12)
})
