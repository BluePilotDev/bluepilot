import assert from 'node:assert/strict'
import test from 'node:test'
import { cloudEventUrl, cloudMetadata, cloudVideoFiles, commaVideo } from './commaCloud.ts'
import { cloudClipInfo, cloudEngagement, cloudEvent, cloudTimeline, summarizeCloudSegment } from './cloudTimeline.ts'
import { cloudAccount, decodeCloudLibrary, emptyCloudLibrary, encodeCloudLibrary, mergeCloudRoutes, retainCloudEvents } from './cloudLibrary.ts'
import { portableClipInfo } from './portableClip.ts'
import { buildSavedReplay } from './savedReplay.ts'

test('comma streams take a route signature and cloud event URLs are limited to comma storage', () => {
  const route = {
    fullname: '0000000000000000|00000001--0123456789', share_exp: 100, share_sig: 'one+two',
    start_time_utc_millis: 100, end_time_utc_millis: 1000,
  }
  const url = new URL(commaVideo(route))
  assert.equal(url.origin, 'https://api.comma.ai')
  assert.equal(url.searchParams.get('sig'), 'one+two')
  assert.equal(commaVideo({ ...route, share_sig: undefined }), '')
  assert.equal(
    cloudEventUrl('https://chffrprivate.blob.core.windows.net/route?sig=signed', 2),
    'https://chffrprivate.blob.core.windows.net/route/2/events.json?sig=signed',
  )
  assert.equal(cloudEventUrl('https://chffrprivate.blob.core.windows.net.example.com/route', 1), null)
})

test('comma bookmarks and older flags use the same tag format as local logs', () => {
  for (const type of ['bookmark', 'flag', 'user_bookmark', 'user_flag']) {
    assert.deepEqual(cloudEvent({ type, route_offset_millis: 1800 }), { time: 1.8, kind: 'tag', name: 'Driver bookmark' })
  }
  assert.equal(cloudEvent({ type: 'bookmark', route_offset_millis: -1 }), undefined)
})

test('uploaded state events produce markers without inventing a disengagement across missing files', () => {
  const state = (second: number, enabled: boolean, alertStatus = 'normal', alertType?: string) =>
    ({ type: 'state', route_offset_millis: second * 1000, data: { enabled, alertStatus, alertType } })
  const frame = (second: number) =>
    ({ type: 'event', route_offset_millis: second * 1000, data: { event_type: 'first_road_camera_frame' } })
  const first = summarizeCloudSegment(0, [frame(0.6), state(2, true), state(57, true, 'userPrompt', 'steerRequired')])
  const second = summarizeCloudSegment(1, [
    frame(60.5), state(60, true, 'userPrompt', 'steerRequired'), state(61, false),
    { type: 'disengage', route_offset_millis: 61_000 }, { type: 'user_bookmark', route_offset_millis: 65_500 },
    state(110, true),
  ])
  const fourth = summarizeCloudSegment(3, [frame(180.5), state(181, false)])
  assert.deepEqual(cloudTimeline([fourth, second, first], 0, 240), {
    videoOffset: 0.6, events: [
      { time: 57, kind: 'alert', name: 'steerRequired' },
      { time: 61, kind: 'disengagement', name: 'Disengaged' },
      { time: 65.5, kind: 'tag', name: 'Driver bookmark' },
    ],
  })
  assert.equal(cloudTimeline([second, fourth], 0, 240).videoOffset, null)
})

test('the offline cloud library keeps older drive metadata and event coverage without playback credentials', () => {
  const device = '0000000000000000'
  const account = cloudAccount('fake.jwt.value')!
  const current = {
    fullname: device + '|00000002--0123456789', start_time_utc_millis: 2000, end_time_utc_millis: 4000,
    share_sig: 'transient-signature', share_exp: 9000, url: 'https://chffrprivate.blob.core.windows.net/private',
    segment_numbers: [0, 3, 3, -1],
  }
  const older = { ...current, fullname: device + '|00000001--0123456789', start_time_utc_millis: 1000 }
  const existing = { ...emptyCloudLibrary, device, devices: [{ dongle_id: device }], routes: [older] }
  const routes = mergeCloudRoutes(existing, [cloudMetadata(current, device)!])
  const files = [summarizeCloudSegment(0, [{ type: 'user_flag', route_offset_millis: 500 }]), summarizeCloudSegment(3, [])]
  const events = retainCloudEvents(existing, older.fullname, files)
  const raw = encodeCloudLibrary(account.scope, { ...existing, routes, events, checkedAt: 5000 })
  assert.doesNotMatch(raw, /fake\.jwt|transient-signature|share_(exp|sig)|blob\.core/)
  const loaded = decodeCloudLibrary(raw, account.scope)
  assert.deepEqual(loaded.routes.map(route => route.fullname), [current.fullname, older.fullname])
  assert.deepEqual(loaded.routes[0].segment_numbers, [0, 3])
  assert.deepEqual(loaded.events, [[older.fullname, files]])
  assert.equal(decodeCloudLibrary(raw, cloudAccount('other.fake.token')!.scope), emptyCloudLibrary)
  assert.equal(cloudMetadata({ ...current, start_time_utc_millis: 8.65e15 }, device), null)
  assert.equal(cloudMetadata(current, '1111111111111111'), null)
})

test('uploaded video URLs must point to the exact drive and keep sparse segment numbers', () => {
  const device = '0000000000000000'
  const name = '00000001--0123456789'
  const route = device + '|' + name
  const second = `https://commadata2.blob.core.windows.net/commadata2/${device}/${name}/1/qcamera.ts?sig=valid%2Btwo`
  const seventh = `https://chffrprivate.blob.core.windows.net/chffrprivate3/v2/${device}/abcde_${name}/6/qcamera.ts?sig=valid`
  const urls = [seventh, second, second.replace('valid', 'duplicate'),
    second.replace(device, '1111111111111111'), second.replace(name, '00000002--0123456789'),
    second.replace('https:', 'http:'), second.replace('blob.core.windows.net', 'blob.core.windows.net.example.test'),
    second.replace('https://', 'https://user@'), second.replace('qcamera.ts', 'dcamera.hevc'), second + '#fragment']
  assert.deepEqual([...cloudVideoFiles({ qcameras: urls }, route)], [[6, seventh], [1, second]])
  assert.equal(cloudVideoFiles({ qcameras: urls }, 'invalid').size, 0)
  assert.equal(cloudVideoFiles({ qcameras: { url: second } }, route).size, 0)
})

test('saved uploaded clips rebase event timing and place missing clips on the saved drive timeline', () => {
  const route = {
    fullname: '0000000000000000|00000001--0123456789',
    start_time_utc_millis: 1_000, end_time_utc_millis: 181_000,
  }
  const previous = summarizeCloudSegment(0, [
    { type: 'state', route_offset_millis: 59_000, data: { enabled: true } },
  ])
  const segment = summarizeCloudSegment(1, [
    { type: 'event', route_offset_millis: 60_500, data: { event_type: 'first_road_camera_frame' } },
    { type: 'state', route_offset_millis: 60_900, data: { enabled: false } },
    { type: 'bookmark', route_offset_millis: 61_000 },
    { type: 'bookmark', route_offset_millis: 69_000 },
  ])
  const info = cloudClipInfo(route, 1, 2, [previous, segment], 4.1, 0.25)
  assert.equal(info.recording?.clock?.firstMs, 60_250)
  assert.equal(info.recording?.clock?.endMs, 64_350)
  assert.equal(info.telemetry.events.length, 2)
  assert.equal(info.telemetry.events[1].time, 0.75)
  assert.equal(info.telemetry.events[0].kind, 'disengagement')
  const portable = portableClipInfo(info)
  assert.match(portable.recording!.device, /^portable-/)
  const clip = { id: 'clip', ...portable }
  const replay = buildSavedReplay([clip], clip, new Map())
  assert.deepEqual(replay.events.map(event => event.time), [60.9, 61])
  assert.equal(replay.duration, 180)
  assert.deepEqual(replay.gaps.map(gap => [gap.start, Math.round(gap.end * 100) / 100]), [[0, 60.25], [64.35, 180]])
  const withoutFrame = cloudClipInfo(route, 1, 2, [previous, { ...segment, firstFrame: null }], 4.1, 0)
  assert.deepEqual(withoutFrame.telemetry.events, [])
  assert.equal(withoutFrame.recording?.clock, undefined)
})

test('cloud engagement spans close at disengagement, at a missing segment and at the end of the drive', () => {
  const state = (second: number, enabled: boolean) =>
    ({ type: 'state', route_offset_millis: second * 1000, data: { enabled, alertStatus: 'normal' } })
  const first = summarizeCloudSegment(0, [state(2, true), state(50, true)])
  const second = summarizeCloudSegment(1, [state(61, false), state(100, true)])
  const fourth = summarizeCloudSegment(3, [state(185, true)])
  assert.deepEqual(cloudEngagement([fourth, second, first], 210), [
    { start: 2, end: 61 }, { start: 100, end: 120 }, { start: 185, end: 210 },
  ])
})
