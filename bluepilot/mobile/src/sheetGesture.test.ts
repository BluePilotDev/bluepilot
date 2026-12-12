import assert from 'node:assert/strict'
import { test } from 'node:test'
import { dismissDuration, releaseVelocity, sheetOffset, shouldDismiss } from './sheetGesture.ts'

test('the sheet follows a downward drag and resists an upward one', () => {
  assert.equal(sheetOffset(120), 120)
  assert.equal(sheetOffset(0), 0)
  assert.ok(sheetOffset(-100) > -25 && sheetOffset(-100) < 0)
})

test('a slow release closes only past 30% of the height', () => {
  assert.equal(shouldDismiss(200, 0.1, 800), false)
  assert.equal(shouldDismiss(260, 0.1, 800), true)
  assert.equal(shouldDismiss(-10, 0, 800), false)
})

test('a downward flick closes from a short pull; a flick back up keeps it open', () => {
  assert.equal(shouldDismiss(40, 0.9, 800), true)
  assert.equal(shouldDismiss(5, 0.9, 800), false)
  assert.equal(shouldDismiss(300, -0.4, 800), false)
})

test('velocity is measured over the last 80 ms', () => {
  assert.equal(releaseVelocity([[0, 0]]), 0)
  assert.equal(releaseVelocity([[0, 0], [100, 0], [150, 50], [180, 80]]), 1)
  assert.equal(releaseVelocity([[0, 0], [16, 16]]), 1)
})

test('the slide out takes 150 to 300 ms', () => {
  assert.equal(dismissDuration(600, 4), 150)
  assert.equal(dismissDuration(600, 0), 300)
  assert.equal(dismissDuration(400, 2), 200)
})
