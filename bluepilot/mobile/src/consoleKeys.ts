/** The phone key bar: keys a touch keyboard lacks, as the bytes a terminal sends for them. */
export type ConsoleKey = 'esc' | 'tab' | 'up' | 'down' | 'left' | 'right' | 'home' | 'end' | 'pipe' | 'tilde' | 'slash' | 'dash'

export const KEY_BAR: readonly { key: ConsoleKey; label: string; name: string }[] = [
  { key: 'esc', label: 'Esc', name: 'Escape' },
  { key: 'tab', label: 'Tab', name: 'Tab' },
  { key: 'up', label: '↑', name: 'Up arrow' },
  { key: 'down', label: '↓', name: 'Down arrow' },
  { key: 'left', label: '←', name: 'Left arrow' },
  { key: 'right', label: '→', name: 'Right arrow' },
  { key: 'pipe', label: '|', name: 'Pipe' },
  { key: 'tilde', label: '~', name: 'Tilde' },
  { key: 'slash', label: '/', name: 'Slash' },
  { key: 'dash', label: '-', name: 'Dash' },
  { key: 'home', label: 'Home', name: 'Home' },
  { key: 'end', label: 'End', name: 'End' },
]

const ARROWS: Partial<Record<ConsoleKey, string>> = { up: 'A', down: 'B', right: 'C', left: 'D', home: 'H', end: 'F' }
const TEXT: Partial<Record<ConsoleKey, string>> = { esc: '\x1b', tab: '\t', pipe: '|', tilde: '~', slash: '/', dash: '-' }

/**
 * The bytes for a key-bar key. applicationCursor follows the terminal's cursor-key mode (DECCKM), which full-screen
 * programs such as less, top and tmux switch on.
 */
export function keySequence(key: ConsoleKey, applicationCursor = false) {
  const arrow = ARROWS[key]
  if (arrow) return (applicationCursor ? '\x1bO' : '\x1b[') + arrow
  return TEXT[key] ?? ''
}

/** Ctrl applied to typed text: Ctrl+C is 0x03, Ctrl+[ is Escape, Ctrl+? is Delete. Other characters pass through. */
export function withControl(data: string) {
  if (data.length !== 1) return data
  const code = data.toUpperCase().charCodeAt(0)
  if (code >= 0x40 && code <= 0x5f) return String.fromCharCode(code & 0x1f)
  if (data === ' ' || data === '2' || data === '@') return '\x00'
  if (data === '?' || data === '8') return '\x7f'
  return data
}

export const FONT_SIZES = { min: 9, max: 24, step: 1, initial: 13 }

export function clampFontSize(size: number) {
  if (!Number.isFinite(size)) return FONT_SIZES.initial
  return Math.min(FONT_SIZES.max, Math.max(FONT_SIZES.min, Math.round(size)))
}

/** Pinch: the font scales with the distance between two fingers, from the size at the start of the gesture. */
export function pinchFontSize(startSize: number, startDistance: number, distance: number) {
  if (!(startDistance > 0) || !(distance > 0)) return clampFontSize(startSize)
  return clampFontSize(startSize * distance / startDistance)
}
