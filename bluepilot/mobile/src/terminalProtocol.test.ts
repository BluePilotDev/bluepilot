import assert from 'node:assert/strict'
import test from 'node:test'
import { concatOutput, inputChunks, openArgument, parseTerminalFrame, PTY_MODE, windowArgument } from './terminalProtocol.ts'
import { supportsDiagnostics, supportsTerminal, supportsTerminalPty } from './protocol.ts'

test('terminal is negotiated only by the parked capability bit', () => {
  assert.equal(supportsTerminal(Uint8Array.of(1)), false)
  assert.equal(supportsTerminal(Uint8Array.of(0, 7)), false)
  assert.equal(supportsTerminal(Uint8Array.of(0, 15)), true)
  assert.equal(supportsTerminalPty(Uint8Array.of(0, 15)), false)
  assert.equal(supportsTerminalPty(Uint8Array.of(0, 24)), true)
  assert.equal(supportsDiagnostics(Uint8Array.of(0, 31)), false)
  assert.equal(supportsDiagnostics(Uint8Array.of(0, 39)), true)
})

test('terminal replies only carry bounded output while the shell is running', () => {
  assert.deepEqual(parseTerminalFrame(Uint8Array.of(1)), { state: 'waiting', output: new Uint8Array() })
  assert.deepEqual(parseTerminalFrame(Uint8Array.of(2, 0xc3, 0xa9)), { state: 'running', output: Uint8Array.of(0xc3, 0xa9) })
  assert.equal(parseTerminalFrame(Uint8Array.of(4)).state, 'denied')
  assert.throws(() => parseTerminalFrame(new Uint8Array()))
  assert.throws(() => parseTerminalFrame(Uint8Array.of(3, 0)))
  const tooMuch = new Uint8Array(194)
  tooMuch[0] = 2
  assert.throws(() => parseTerminalFrame(tooMuch))
  assert.equal(parseTerminalFrame(tooMuch, true).output.length, 193, 'a PTY session fills a Bluetooth payload')
  const overPayload = new Uint8Array(497)
  overPayload[0] = 2
  assert.throws(() => parseTerminalFrame(overPayload, true))
})

test('a PTY session opens with its window size packed into the argument', () => {
  assert.equal(openArgument(), 0)
  assert.equal(windowArgument({ rows: 40, columns: 100 }), 40 << 12 | 100)
  assert.equal(openArgument({ rows: 40, columns: 100 }), PTY_MODE | 40 << 12 | 100)
  assert.ok(openArgument({ rows: 300, columns: 500 }) < 1 << 24)
  for (const size of [{ rows: 1, columns: 80 }, { rows: 24, columns: 501 }, { rows: Number.NaN, columns: 80 }]) {
    assert.throws(() => windowArgument(size))
  }
})

test('input is split to the link size and output is joined in order', () => {
  const input = new TextEncoder().encode('ls -la /data\n')
  const chunks = inputChunks(input, 5)
  assert.deepEqual(chunks.map(chunk => chunk.length), [5, 5, 3])
  assert.deepEqual(concatOutput(chunks), input)
  assert.equal(inputChunks(Uint8Array.of(1, 2), 0).length, 2)
})
