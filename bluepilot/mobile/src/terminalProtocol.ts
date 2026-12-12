export const TERMINAL_STATES = ['waiting', 'running', 'closed', 'denied', 'failed'] as const
export type TerminalState = typeof TERMINAL_STATES[number]
export type TerminalFrame = { state: TerminalState; output: Uint8Array }
export type TerminalSize = { rows: number; columns: number }
export type TerminalLink = {
  /** The comma runs a PTY shell for a terminal emulator: escape sequences, window size and full-page output. */
  pty: boolean
  open: (signal: AbortSignal, size?: TerminalSize) => Promise<TerminalFrame>
  poll: (signal: AbortSignal) => Promise<TerminalFrame>
  /** Sends input and returns any output that came back with it. */
  send: (input: Uint8Array, signal: AbortSignal) => Promise<Uint8Array>
  resize?: (size: TerminalSize, signal: AbortSignal) => Promise<void>
  close: () => Promise<void>
}

export const TERMINAL_OPEN = 68
export const TERMINAL_POLL = 69
export const TERMINAL_INPUT = 70
export const TERMINAL_CLOSE = 71
export const TERMINAL_RESIZE = 77
export const PTY_MODE = 1 << 23
export const LEGACY_INPUT_LIMIT = 128
export const PTY_INPUT_LIMIT = 480
const LEGACY_FRAME_LIMIT = 193
const PTY_FRAME_LIMIT = 496

export function windowArgument({ rows, columns }: TerminalSize) {
  const height = Math.round(rows), width = Math.round(columns)
  if (!(height >= 2 && height <= 300 && width >= 2 && width <= 500)) throw new Error('Invalid terminal size.')
  return height << 12 | width
}

export function openArgument(size?: TerminalSize) {
  return size ? PTY_MODE | windowArgument(size) : 0
}

export function parseTerminalFrame(bytes: Uint8Array, pty = false): TerminalFrame {
  const state = TERMINAL_STATES[bytes[0] - 1]
  if (!state || bytes.length > (pty ? PTY_FRAME_LIMIT : LEGACY_FRAME_LIMIT) || (state !== 'running' && bytes.length !== 1)) {
    throw new Error('Unexpected Bluetooth terminal reply.')
  }
  return { state, output: bytes.subarray(1) }
}

/** Splits input into Bluetooth-sized pieces. A UTF-8 character may span two pieces: the PTY reassembles the bytes. */
export function inputChunks(input: Uint8Array, size: number) {
  const chunks: Uint8Array[] = []
  const step = Math.max(1, Math.floor(size))
  for (let offset = 0; offset < input.length; offset += step) chunks.push(input.subarray(offset, offset + step))
  return chunks
}

export function concatOutput(parts: Uint8Array[]) {
  const total = parts.reduce((sum, part) => sum + part.length, 0)
  const output = new Uint8Array(total)
  let offset = 0
  for (const part of parts) {
    output.set(part, offset)
    offset += part.length
  }
  return output
}
