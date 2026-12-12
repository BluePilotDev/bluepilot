import { holdSession } from './sessionHolds.ts'

/**
 * Whether the console has a shell open on the comma. Moving the session to another transport closes the session it
 * was on, and the comma ends that session's shell with it, so an open shell holds the session (sessionHolds.ts).
 */
let open = false
let release: (() => void) | null = null
const listeners = new Set<(open: boolean) => void>()

export const consoleShellOpen = () => open

export function setConsoleShellOpen(value: boolean) {
  if (value === open) return
  open = value
  if (open) release = holdSession()
  else {
    release?.()
    release = null
  }
  for (const listener of listeners) listener(open)
}

export function watchConsoleShell(listener: (open: boolean) => void) {
  listeners.add(listener)
  return () => { listeners.delete(listener) }
}
