import assert from 'node:assert/strict'
import test from 'node:test'
import { createSessionLink, SessionClosed } from './sessionLink.ts'
import { sessionHeld } from './sessionHolds.ts'

type Fake = {
  mode: 'parked'; identity: string; transport: 'ble' | 'wifi'; disconnect: () => Promise<void>
  disconnected: boolean; calls: string[]
  getStatus: (signal?: AbortSignal) => Promise<string>
  setValue: (value: number) => Promise<number>
  getSettings: () => Promise<string>
  setSetting: (key: string) => Promise<string>
  diagnostics: { read: () => Promise<string> }
  repairs?: { get: () => Promise<string>; arm: () => Promise<{ token: number }>; confirm: (token: number) => Promise<string> }
  hold?: Promise<void>
  fail?: Error
}

function fake(transport: 'ble' | 'wifi', name = transport): Fake {
  const link: Fake = {
    mode: 'parked', identity: 'comma', transport, disconnected: false, calls: [],
    disconnect: async () => { link.disconnected = true },
    getStatus: async () => {
      link.calls.push('getStatus')
      await link.hold
      if (link.fail) throw link.fail
      return name
    },
    setValue: async value => {
      link.calls.push('setValue')
      await link.hold
      if (link.fail) throw link.fail
      return value
    },
    getSettings: async () => { link.calls.push('getSettings'); return 'settings' },
    setSetting: async key => { link.calls.push(`setSetting:${key}`); return key },
    diagnostics: { read: async () => name },
    repairs: {
      get: async () => name,
      arm: async () => ({ token: 7 }),
      confirm: async token => { link.calls.push(`confirm:${token}`); return name },
    },
  }
  return link
}

test('keeps one object for the screens while the session moves from Bluetooth to Wi-Fi', async () => {
  const ble = fake('ble')
  const session = createSessionLink(ble)
  const { link } = session
  const getStatus = link.getStatus
  assert.equal(await link.getStatus(), 'ble')
  assert.equal(link.transport, 'ble')
  const wifi = fake('wifi')
  session.swap(wifi)
  assert.equal(session.link, link)
  assert.equal(link.getStatus, getStatus)
  assert.equal(link.transport, 'wifi')
  assert.equal(await link.getStatus(), 'wifi')
  assert.equal(ble.disconnected, true)
  assert.equal(link.diagnostics, wifi.diagnostics)
  assert.equal('repairs' in link, true)
})

test('lets calls running on the old session finish before closing it', async () => {
  const ble = fake('ble')
  let release!: () => void
  ble.hold = new Promise(resolve => { release = resolve })
  const session = createSessionLink(ble, 60_000)
  const running = session.link.setValue(3)
  await Promise.resolve()
  session.swap(fake('wifi'))
  assert.equal(ble.disconnected, false)
  release()
  assert.equal(await running, 3)
  assert.equal(ble.disconnected, true)
})

test('closes an old session that never finishes after the drain time', async () => {
  const ble = fake('ble')
  ble.hold = new Promise(() => {})
  const session = createSessionLink(ble, 5)
  void session.link.setValue(1)
  await Promise.resolve()
  session.swap(fake('wifi'))
  await new Promise(resolve => setTimeout(resolve, 20))
  assert.equal(ble.disconnected, true)
})

test('holds calls while suspended and runs them on the session that resumes', async () => {
  const session = createSessionLink(fake('wifi'))
  session.suspend()
  assert.equal(session.suspended(), true)
  const waiting = session.link.getStatus()
  session.swap(fake('ble', 'back'))
  assert.equal(await waiting, 'back')
  assert.equal(session.suspended(), false)
})

test('runs a read cut short by a drop once more, and never a write', async () => {
  const wifi = fake('wifi')
  let release!: () => void
  wifi.hold = new Promise(resolve => { release = resolve })
  wifi.fail = new Error('dropped')
  const session = createSessionLink(wifi)
  const read = session.link.getStatus()
  const write = session.link.setValue(5)
  await Promise.resolve()
  session.suspend()
  release()
  const next = fake('ble', 'next')
  session.swap(next)
  assert.equal(await read, 'next')
  await assert.rejects(write, /dropped/)
  assert.deepEqual(next.calls, ['getStatus'])
})

test('does not retry a read that failed on the session still open', async () => {
  const ble = fake('ble')
  ble.fail = new Error('refused')
  const session = createSessionLink(ble)
  await assert.rejects(session.link.getStatus(), /refused/)
  assert.deepEqual(ble.calls, ['getStatus'])
})

test('rejects waiting calls when closed, and a waiting call whose signal aborts', async () => {
  const session = createSessionLink(fake('wifi'))
  session.suspend()
  const controller = new AbortController()
  const aborted = session.link.getStatus(controller.signal)
  controller.abort(new Error('left'))
  await assert.rejects(aborted, /left/)
  const waiting = session.link.getStatus()
  session.close()
  await assert.rejects(waiting, SessionClosed)
  await assert.rejects(session.link.getStatus(), SessionClosed)
})

test('reads settings on a session that took over before writing one', async () => {
  const ble = fake('ble')
  const session = createSessionLink(ble)
  await session.link.getSettings()
  await session.link.setSetting('a')
  assert.deepEqual(ble.calls, ['getSettings', 'setSetting:a'])
  const wifi = fake('wifi')
  session.swap(wifi)
  await session.link.setSetting('b')
  await session.link.setSetting('c')
  assert.deepEqual(wifi.calls, ['getSettings', 'setSetting:b', 'setSetting:c'])
})

test('forwards call groups and holds the session from arm to confirm', async () => {
  const session = createSessionLink(fake('ble'))
  const repairs = session.link.repairs!
  assert.equal(await repairs.get(), 'ble')
  const armed = await repairs.arm()
  assert.equal(sessionHeld(), true)
  await repairs.confirm(armed.token)
  assert.equal(sessionHeld(), false)
  session.swap(fake('wifi'))
  assert.equal(session.link.repairs, repairs)
  assert.equal(await repairs.get(), 'wifi')
})

test('disconnect closes the session it is on', async () => {
  const ble = fake('ble')
  const session = createSessionLink(ble)
  await session.link.disconnect()
  assert.equal(ble.disconnected, true)
  assert.equal(session.closed(), true)
  assert.equal(session.link.mode, 'parked')
  assert.equal(session.link.identity, 'comma')
})
