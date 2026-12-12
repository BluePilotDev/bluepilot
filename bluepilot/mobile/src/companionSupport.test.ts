import assert from 'node:assert/strict'
import test from 'node:test'
import { clearPhoneSupportHistory, notePhoneEvent, parseCompanionSupport, phoneSupportLines, recentWarning, supportDeviceLines,
  warningTitle } from './companionSupport.ts'

test('support details only render known fields and warning codes', () => {
  const details = parseCompanionSupport({
    revision: 1, services: { companion: { state: 'active', result: 'private journal line', restarts: 0 } },
    bluetooth: { powered: true, advertisements: 1, address: 'private MAC' },
    wifi: { state: 'connected', hotspotSupported: true, ssid: 'private Wi-Fi name' },
    events: [{ time: 123, level: 'error', component: 'radio', reason: 'private warning', message: 'private log' }],
  })
  assert.deepEqual(details.events, [{ time: 123, level: 'error', component: 'radio' }])
  assert.match(supportDeviceLines(details).join('\n'), /Temporary hotspot supported: yes/)
  assert.doesNotMatch(JSON.stringify(details), /private/)
  assert.throws(() => parseCompanionSupport({ ...details, events: Array(13).fill(null) }))
})

test('support exports grouped accelerator errors and active alerts without raw log fields', () => {
  const data = {
    revision: 1, services: {}, bluetooth: {}, wifi: {}, events: null,
    accelerator: {
      logAvailable: true,
      jetlink: { alerts: [], recent: [
        { code: 'ENGINE_BUILD', severity: 'error', timestamp: 1796679610, count: 3, message: 'private raw log' },
        { code: 'UNKNOWN_PRIVATE_CODE', severity: 'warning', timestamp: 1796679610, count: 1 },
        { code: 'HOST_TIMEOUT', severity: 'warning', timestamp: null, count: 30 },
      ] },
      chestnut: { recent: [], alerts: [{ code: 'POWER_LOST', severity: 'error', path: 'private path' }] },
    },
  }
  const details = parseCompanionSupport(data)
  const report = supportDeviceLines(details).join('\n')
  assert.match(report, /JetLink\n.*Model engine build failed \(ENGINE_BUILD\).*3 occurrences/)
  assert.match(report, /Chestnut\nActive error · 12V power lost \(POWER_LOST\)/)
  assert.doesNotMatch(report, /private|HOST_TIMEOUT/i)
  assert.doesNotMatch(JSON.stringify(details), /private/i)
  assert.equal(parseCompanionSupport({ ...data, accelerator: { logAvailable: true } }).accelerator, undefined)
  const withoutLogs = parseCompanionSupport({ ...data, accelerator: { ...data.accelerator, logAvailable: false } })
  assert.match(supportDeviceLines(withoutLogs).join('\n'), /Log history unavailable/)
})

test('phone history keeps twelve events for the selected pairing and clears when forgotten', () => {
  for (let i = 0; i < 14; i++) notePhoneEvent('device-one', 'reconnect_failed')
  notePhoneEvent('device-two', 'hotspot_join_failed')
  assert.equal(phoneSupportLines('device-one').length, 12)
  assert.match(phoneSupportLines('device-two').join(), /hotspot join failed/)
  assert.doesNotMatch(phoneSupportLines('device-one').join(), /hotspot|device-one/)
  clearPhoneSupportHistory()
  assert.deepEqual(phoneSupportLines('device-one'), [])
})

test('Home shows only the newest Bluetooth warning from the last 15 minutes', () => {
  const now = 1_800_000_000_000
  const at = (secondsAgo: number) => now / 1000 - secondsAgo
  const old = { time: at(3_600), level: 'error' as const, component: 'radio' as const, count: 5 }
  const fresh = { time: at(240), level: 'warning' as const, component: 'radio' as const, reason: 'advertising_failed' as const }
  assert.deepEqual(recentWarning([fresh, old], now), { warning: fresh, age: 240 })
  assert.equal(recentWarning([old], now), null)
  assert.equal(recentWarning([{ ...fresh, time: at(15 * 60) }], now), null)
  assert.equal(recentWarning([], now), null)
  assert.equal(recentWarning(null, now), null)
  // A comma clock slightly ahead reads as just now; far ahead, the time means nothing.
  assert.equal(recentWarning([{ ...fresh, time: at(-30) }], now)?.age, 0)
  assert.equal(recentWarning([{ ...fresh, time: at(-600) }], now), null)
})

test('warning titles name the reason when the comma gave one', () => {
  assert.equal(warningTitle({ time: 0, level: 'warning', component: 'radio', reason: 'advertising_failed' }), 'Bluetooth advertising failed')
  assert.equal(warningTitle({ time: 0, level: 'error', component: 'radio' }), 'Bluetooth radio')
  assert.equal(warningTitle({ time: 0, level: 'warning', component: 'companion' }), 'Companion service')
})
