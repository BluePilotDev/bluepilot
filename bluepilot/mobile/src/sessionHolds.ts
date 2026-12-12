/**
 * Work tied to the Companion session that is open now: a console shell, a clip transfer on that session's media grant,
 * an armed action waiting for its confirm. The comma ends all of these with the session, so the app does not move the
 * session to another transport (Bluetooth to Wi-Fi or back) while any is held.
 */
const holds = new Set<symbol>()
const listeners = new Set<(held: boolean) => void>()

function changed() {
  const held = holds.size > 0
  for (const listener of listeners) listener(held)
}

/** Holds the session on its transport until the returned release is called. Releasing twice is harmless. */
export function holdSession(): () => void {
  const hold = Symbol('session hold')
  holds.add(hold)
  if (holds.size === 1) changed()
  return () => {
    if (holds.delete(hold) && holds.size === 0) changed()
  }
}

/** A hold that also ends by itself after `ms`, for work that may never report back (an armed action left unconfirmed). */
export function holdSessionFor(ms: number): () => void {
  const release = holdSession()
  const timer = setTimeout(release, ms)
  return () => {
    clearTimeout(timer)
    release()
  }
}

export const sessionHeld = () => holds.size > 0

/** Calls the listener with true when the first hold starts and false when the last ends. */
export function watchSessionHolds(listener: (held: boolean) => void) {
  listeners.add(listener)
  return () => { listeners.delete(listener) }
}
