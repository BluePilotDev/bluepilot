import type { LogLevel, LogLine, LogPage } from './diagnosticsProtocol'
import { redactLog } from './logRedaction.ts'

export const BUFFER_LIMIT = 8000
export type ViewerLine = LogLine & { id: number }
export type LogBuffer = { lines: ViewerLine[]; nextId: number; dropped: number }

export const emptyBuffer = (): LogBuffer => ({ lines: [], nextId: 1, dropped: 0 })

function number(buffer: LogBuffer, lines: LogLine[]) {
  return lines.map((line, index) => ({ ...line, id: buffer.nextId + index }))
}

/** Adds a followed page at the end. The oldest lines go once the buffer is full. */
export function appendPage(buffer: LogBuffer, page: Pick<LogPage, 'lines' | 'skipped'>, limit = BUFFER_LIMIT): LogBuffer {
  const marker: LogLine[] = page.skipped > 0 ? [{ time: null, level: 'W', text: `… ${page.skipped.toLocaleString()} skipped to catch up …` }] : []
  const added = number(buffer, [...marker, ...page.lines])
  const lines = [...buffer.lines, ...added]
  const overflow = Math.max(0, lines.length - limit)
  return { lines: overflow ? lines.slice(overflow) : lines, nextId: buffer.nextId + added.length, dropped: buffer.dropped + overflow }
}

/** Adds earlier lines at the start, keeping the newest when the buffer is full. */
export function prependPage(buffer: LogBuffer, lines: LogLine[], limit = BUFFER_LIMIT): LogBuffer {
  const room = Math.max(0, limit - buffer.lines.length)
  const kept = lines.slice(Math.max(0, lines.length - room))
  return { lines: [...number(buffer, kept), ...buffer.lines], nextId: buffer.nextId + kept.length, dropped: buffer.dropped }
}

export type LogFilter = { levels: ReadonlySet<LogLevel>; search: string }

/** Lines without a level (plain text, the manager pane) are always shown: level filters apply to structured logs. */
export function filterLines(lines: ViewerLine[], { levels, search }: LogFilter) {
  const query = search.trim().toLowerCase()
  return lines.filter(line => (line.level === null || levels.has(line.level)) &&
    (!query || stripAnsi(line.text).toLowerCase().includes(query)))
}

export function matchRanges(text: string, search: string) {
  const query = search.trim().toLowerCase()
  if (!query) return []
  const ranges: [number, number][] = []
  const lower = text.toLowerCase()
  for (let index = lower.indexOf(query); index >= 0 && ranges.length < 50; index = lower.indexOf(query, index + query.length)) {
    ranges.push([index, index + query.length])
  }
  return ranges
}

/** The first line at or after a time; lines without a time keep their place after the timed line before them. */
export function lineAtTime(lines: ViewerLine[], time: number) {
  let last: ViewerLine | null = null
  for (const line of lines) {
    if (line.time !== null) {
      if (line.time >= time) return line
      last = line
    }
  }
  return last
}

const ANSI = /\x1b\[[0-?]*[ -/]*[@-~]|\x1b[@-Z\\-_]/g

export function stripAnsi(text: string) {
  return text.replace(ANSI, '')
}

export type Styled = { text: string; color: string | null; bold: boolean }
const COLORS = ['black', 'red', 'green', 'yellow', 'blue', 'magenta', 'cyan', 'white']

/** Splits colored manager output into runs. Only the basic and bright foreground colors and bold are kept. */
export function ansiRuns(text: string): Styled[] {
  const runs: Styled[] = []
  let color: string | null = null, bold = false, last = 0
  const push = (end: number) => {
    if (end > last) runs.push({ text: text.slice(last, end), color, bold })
  }
  for (const match of text.matchAll(ANSI)) {
    push(match.index)
    last = match.index + match[0].length
    if (!match[0].endsWith('m') || !match[0].startsWith('\x1b[')) continue
    const codes = match[0].slice(2, -1).split(';').map(code => Number(code || 0))
    for (const code of codes) {
      if (code === 0) { color = null; bold = false }
      else if (code === 1) bold = true
      else if (code === 22) bold = false
      else if (code === 39) color = null
      else if (code >= 30 && code <= 37) color = COLORS[code - 30]
      else if (code >= 90 && code <= 97) color = COLORS[code - 90]
    }
  }
  push(text.length)
  return runs
}

const stamp = (time: number | null) => time === null ? '' : new Date(time * 1000).toISOString().replace('T', ' ').slice(0, 23)

/** Plain, redacted text for copy and share. */
export function exportLines(lines: LogLine[], title: string) {
  return [`BluePilot Companion log: ${title}`, `Exported ${new Date().toISOString()}`, 'Locations, VINs, dongle IDs and secrets are redacted.', '',
    ...lines.map(line => [stamp(line.time), line.level ?? '', redactLog(stripAnsi(line.text))].filter(Boolean).join(' '))].join('\n')
}

/** How often to ask for the next page: at once when the comma said more is waiting, otherwise by link speed. */
export function followDelay(page: Pick<LogPage, 'more' | 'link'>) {
  return page.more ? 0 : page.link === 'wifi' ? 500 : 1200
}
