import assert from 'node:assert/strict'
import { test } from 'node:test'
import { type HudSample, type LeadSample, type SceneSample, hudAt, sceneAt, sliceScene } from './routeScene.ts'

const line = (cm: number) => Array(8).fill(cm)
const scene: SceneSample[] = [
  [0, line(0), line(-180), null],
  [0.5, line(100), line(-80), line(180)],
  [3, line(200), null, null],
]
const leads: LeadSample[] = [[0.2, [30, 0.5]], [1.0, null]]

test('the road eases between the samples either side, in metres', () => {
  const frame = sceneAt(scene, leads, 0.2)!
  assert.equal(frame.road.path[0], 0.4)
  assert.equal(frame.road.left![0], -1.4)
  assert.equal(frame.road.right, null) // one side unsure: the nearer sample decides
  assert.deepEqual(frame.lead, { distanceM: 30, offsetM: 0.5 })
})

test('a gap in the recording draws no road instead of a guess', () => {
  assert.equal(sceneAt(scene, leads, 1.8), null)
  assert.equal(sceneAt(scene, leads, 2.5)!.road.path[0], 2)
  assert.equal(sceneAt([], leads, 0), null)
  assert.equal(sceneAt(undefined, undefined, 0), null)
})

test('the lead holds for a second, and goes when the radar lost it', () => {
  assert.equal(sceneAt(scene, leads, 0.1)!.lead, null)
  assert.deepEqual(sceneAt(scene, leads, 0.45)!.lead, { distanceM: 30, offsetM: 0.5 })
  assert.equal(sceneAt([[0, line(0), null, null], [1.4, line(0), null, null]], leads, 1.2)!.lead, null)
})

test('slicing shifts samples to the start of the range', () => {
  assert.deepEqual(sliceScene(leads, 0.1, 0.9), [[0.1, [30, 0.5]]])
  assert.deepEqual(sliceScene(leads, 0, 2, -5)?.map(([time]) => time), [5.2, 6])
})

test('the wheel eases between HUD samples and the rest holds the latest', () => {
  const hud: HudSample[] = [[0, 0, 105, 24.6, [1, 1, 0, 90, 4, 2]], [0.25, 10, null, null, null]]
  const frame = hudAt(hud, 0.1)!
  assert.equal(frame.steeringDeg, 4)
  assert.equal(frame.setKph, 105)
  assert.deepEqual(frame.driver, { watching: true, face: true, distracted: false, awareness: 90, yaw: 4, pitch: 2 })
  assert.equal(hudAt(hud, 0.3)!.setKph, null)
  assert.equal(hudAt(hud, 3), null)
})
