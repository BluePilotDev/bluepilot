import { holdSessionFor } from './sessionHolds.ts'

/**
 * One parked comma, as the screens see it, for as long as the app stays paired and in reach of it.
 *
 * Each Companion session runs over one transport, Bluetooth or the local Wi-Fi network, and a new session is opened to
 * change transport or to recover from a drop. The screens hold this object instead: it passes each call to the session
 * open now, so moving from Bluetooth to Wi-Fi, or reconnecting after a short drop, does not reset what they show.
 *
 * - swap: a new session takes over. Calls already running on the old one finish there before it is closed.
 * - suspend: the session dropped. New calls wait for the next one (resume) or fail when the link is closed.
 * - A read (get*, ping) cut short because its session dropped or was replaced runs once more on the next session.
 *   Writes never run twice: they fail and the screen reports it.
 */
export type SessionTransportKind = 'ble' | 'wifi'
export type SessionBase = { mode: 'parked'; identity: string; transport: SessionTransportKind; disconnect: () => Promise<void> }

export class SessionClosed extends Error {}

// Members read from the session open now rather than forwarded: their identity changes with it, so a screen that keys
// on them starts again on the new session. The diagnostics grant, the hotspot and the terminal belong to one session.
const SESSION_OWNED = new Set<PropertyKey>(['hotspot', 'diagnostics', 'terminal'])
// Members that are groups of calls, forwarded the same way as top-level calls.
const GROUPS = new Set<PropertyKey>(['maps', 'repairs'])
const RETRYABLE = /^(get[A-Z]?\w*|ping)$/
// An armed action's token is good only on the session that armed it (sessionHolds.ts).
const ARMED_HOLD_MS = 60_000
export const DRAIN_MS = 15_000

type AnyFunction = (...args: unknown[]) => unknown

export type SessionLink<T extends SessionBase> = {
  /** The stable object to hand to the screens. */
  readonly link: T
  readonly identity: string
  /** The session open now, or null while suspended or after close. */
  current: () => T | null
  /** The transport of the session open now, or of the last one while suspended. */
  transport: () => SessionTransportKind
  suspended: () => boolean
  closed: () => boolean
  swap: (next: T) => void
  suspend: () => void
  close: (reason?: Error) => void
  subscribe: (listener: () => void) => () => void
}

export function createSessionLink<T extends SessionBase>(first: T, drainMs = DRAIN_MS): SessionLink<T> {
  let active: T | null = first
  let last: T = first
  let ended: Error | null = null
  const waiters = new Set<{ resolve: (link: T) => void; reject: (error: unknown) => void }>()
  const listeners = new Set<() => void>()
  const running = new Map<T, number>()
  const retiring = new Map<T, ReturnType<typeof setTimeout>>()
  const settingsRead = new WeakSet<T>()
  const methods = new Map<string, AnyFunction>()
  const groups = new Map<PropertyKey, object>()
  let releaseArmed: (() => void) | null = null

  const notify = () => { for (const listener of listeners) listener() }

  function finishRetire(link: T) {
    clearTimeout(retiring.get(link))
    retiring.delete(link)
    void link.disconnect().catch(() => {})
  }

  function retire(link: T) {
    if (retiring.has(link)) return
    if (!running.get(link)) {
      void link.disconnect().catch(() => {})
      return
    }
    retiring.set(link, setTimeout(() => finishRetire(link), drainMs))
  }

  function ready(signal?: AbortSignal): Promise<T> {
    if (ended) return Promise.reject(ended)
    if (active) return Promise.resolve(active)
    if (signal?.aborted) return Promise.reject(signal.reason)
    return new Promise((resolve, reject) => {
      const abort = () => waiter.reject(signal?.reason)
      const waiter = {
        resolve: (link: T) => { done(); resolve(link) },
        reject: (error: unknown) => { done(); reject(error) },
      }
      function done() {
        waiters.delete(waiter)
        signal?.removeEventListener('abort', abort)
      }
      signal?.addEventListener('abort', abort, { once: true })
      waiters.add(waiter)
    })
  }

  async function call(name: string, pick: (link: T) => AnyFunction | undefined, args: unknown[]) {
    const signal = args.find((arg): arg is AbortSignal => typeof AbortSignal !== 'undefined' && arg instanceof AbortSignal)
    for (let attempt = 0; ; attempt++) {
      const target = await ready(signal)
      const method = pick(target)
      if (typeof method !== 'function') throw new Error('This comma does not offer that.')
      running.set(target, (running.get(target) ?? 0) + 1)
      try {
        // Writes check the settings the session last read. A session that took over has read none, so read them
        // first: an unchanged setting then writes as before, a changed one is refused as it would have been.
        if (name === 'setSetting' && !settingsRead.has(target)) {
          await (target as unknown as { getSettings: (signal?: AbortSignal) => Promise<unknown> }).getSettings()
          settingsRead.add(target)
        }
        const result = await method(...args)
        if (name === 'getSettings') settingsRead.add(target)
        if (name.endsWith('.arm') && result && typeof result === 'object' && 'token' in result) {
          releaseArmed?.()
          releaseArmed = holdSessionFor(ARMED_HOLD_MS)
        }
        return result
      } catch (error) {
        if (attempt === 0 && RETRYABLE.test(name.slice(name.lastIndexOf('.') + 1)) && target !== active && !ended &&
            !signal?.aborted) continue
        throw error
      } finally {
        if (name.endsWith('.confirm')) {
          releaseArmed?.()
          releaseArmed = null
        }
        const count = (running.get(target) ?? 1) - 1
        if (count > 0) running.set(target, count)
        else {
          running.delete(target)
          if (retiring.has(target)) finishRetire(target)
        }
      }
    }
  }

  function forward(name: string, pick: (link: T) => AnyFunction | undefined) {
    let method = methods.get(name)
    if (!method) {
      method = (...args: unknown[]) => call(name, pick, args)
      methods.set(name, method)
    }
    return method
  }

  function group(key: PropertyKey) {
    let value = groups.get(key)
    if (!value) {
      const owner = (link: T) => (link as Record<PropertyKey, unknown>)[key] as Record<string, unknown> | undefined
      value = new Proxy({}, {
        get: (_, member) => typeof member !== 'string' || typeof owner(active ?? last)?.[member] !== 'function' ?
          owner(active ?? last)?.[member as string] :
          forward(`${String(key)}.${member}`, link => owner(link)?.[member] as AnyFunction | undefined),
        has: (_, member) => member in (owner(active ?? last) ?? {}),
      })
      groups.set(key, value)
    }
    return value
  }

  async function disconnect() {
    const link = active
    close(new SessionClosed('The comma disconnected.'))
    await link?.disconnect()
  }

  const link = new Proxy({} as T, {
    get(_, key) {
      if (key === 'mode') return 'parked'
      if (key === 'identity') return first.identity
      if (key === 'transport') return (active ?? last).transport
      if (key === 'disconnect') return disconnect
      const source = (active ?? last) as Record<PropertyKey, unknown>
      const value = source[key]
      if (value === undefined || value === null || SESSION_OWNED.has(key)) return value
      if (GROUPS.has(key)) return group(key)
      if (typeof value === 'function' && typeof key === 'string') {
        return forward(key, target => (target as Record<string, unknown>)[key] as AnyFunction | undefined)
      }
      return value
    },
    has: (_, key) => key in (active ?? last),
  })

  function close(reason = new SessionClosed('The comma disconnected.')) {
    if (ended) return
    ended = reason
    active = null
    releaseArmed?.()
    releaseArmed = null
    for (const waiter of [...waiters]) waiter.reject(reason)
    notify()
  }

  return {
    link,
    identity: first.identity,
    current: () => active,
    transport: () => (active ?? last).transport,
    suspended: () => !ended && active === null,
    closed: () => ended !== null,
    swap(next) {
      if (ended || next === active) return
      const previous = active
      active = last = next
      for (const waiter of [...waiters]) waiter.resolve(next)
      if (previous) retire(previous)
      notify()
    },
    suspend() {
      if (ended || !active) return
      active = null
      notify()
    },
    close,
    subscribe(listener) {
      listeners.add(listener)
      return () => { listeners.delete(listener) }
    },
  }
}
