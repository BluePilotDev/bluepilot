import { Fragment, useCallback, useEffect, useMemo, useRef, useState } from 'react'
import { LOG_LEVELS, parseLogPage, parseLogSources } from './diagnosticsProtocol'
import type { LogGroup, LogLevel, LogSource } from './diagnosticsProtocol'
import type { DiagnosticsReader } from './diagnosticsTransport'
import { WifiReadFailed } from './diagnosticsTransport'
import { ansiRuns, appendPage, emptyBuffer, exportLines, filterLines, followDelay, lineAtTime, matchRanges, prependPage } from './logBuffer'
import type { LogBuffer, ViewerLine } from './logBuffer'
import { shareTextFile } from './shareTextFile'

const GROUP_LABELS: Record<LogGroup, string> = {
  live: 'Live', openpilot: 'openpilot (swaglog)', system: 'System', crashes: 'Crash logs', bluepilot: 'BluePilot files',
}
const LEVEL_LABELS: Record<LogLevel, string> = { D: 'Debug', I: 'Info', W: 'Warning', E: 'Error', C: 'Critical' }
const RENDER_LIMIT = 1_500
const timeFormat = new Intl.DateTimeFormat(undefined, { hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false })

function Highlighted({ text, search }: { text: string; search: string }) {
  const runs = ansiRuns(text)
  const plain = runs.map(run => run.text).join('')
  const ranges = matchRanges(plain, search)
  let offset = 0
  return <>{runs.map((run, index) => {
    const start = offset
    offset += run.text.length
    const className = [run.color ? `ansi-${run.color}` : '', run.bold ? 'ansi-bold' : ''].filter(Boolean).join(' ') || undefined
    const pieces: JSX.Element[] = []
    let cursor = 0
    for (const [from, to] of ranges) {
      const a = Math.max(from - start, cursor), b = Math.min(to - start, run.text.length)
      if (b <= a) continue
      if (a > cursor) pieces.push(<Fragment key={cursor}>{run.text.slice(cursor, a)}</Fragment>)
      pieces.push(<mark key={`m${a}`}>{run.text.slice(a, b)}</mark>)
      cursor = b
    }
    if (cursor < run.text.length) pieces.push(<Fragment key={cursor}>{run.text.slice(cursor)}</Fragment>)
    return <span key={index} className={className}>{pieces}</span>
  })}</>
}

export function LogViewer({ reader, onReaderFailed, active, autoOpen = false }: {
  reader: DiagnosticsReader; onReaderFailed: () => DiagnosticsReader; active: boolean
  /** Open the first live log as soon as the list arrives (the Logs tab). */
  autoOpen?: boolean
}) {
  const readerRef = useRef(reader)
  readerRef.current = reader
  const [sources, setSources] = useState<LogSource[] | null>(null)
  const [sourceIndex, setSourceIndex] = useState<number | null>(null)
  const [buffer, setBuffer] = useState<LogBuffer>(emptyBuffer)
  const [following, setFollowing] = useState(true)
  const [olderAvailable, setOlderAvailable] = useState(false)
  const [loading, setLoading] = useState(false)
  const [search, setSearch] = useState('')
  const [levels, setLevels] = useState<ReadonlySet<LogLevel>>(() => new Set(LOG_LEVELS))
  const [wrap, setWrap] = useState(true)
  const [jump, setJump] = useState('')
  const [status, setStatus] = useState('')
  const [error, setError] = useState('')
  const [highlight, setHighlight] = useState<number | null>(null)
  const list = useRef<HTMLDivElement>(null)
  const stick = useRef(true)
  const generation = useRef(0)

  const read = useCallback(async (kind: Parameters<DiagnosticsReader['read']>[0], argument: number, signal?: AbortSignal) => {
    try {
      return await readerRef.current.read(kind, argument, signal)
    } catch (problem) {
      if (!(problem instanceof WifiReadFailed)) throw problem
      readerRef.current = onReaderFailed()
      setStatus('Wi-Fi dropped. Continuing over Bluetooth.')
      return readerRef.current.read(kind, argument, signal)
    }
  }, [onReaderFailed])

  const loadSources = useCallback(async () => {
    setError('')
    setLoading(true)
    try {
      const found = parseLogSources(await read('sources', 0))
      setSources(found)
      setSourceIndex(null)
      setBuffer(emptyBuffer())
    } catch {
      setError('Could not list the logs on the comma.')
    } finally {
      setLoading(false)
    }
  }, [read])

  useEffect(() => {
    if (active && sources === null) void loadSources()
  }, [active, sources, loadSources])

  const open = useCallback(async (index: number) => {
    const current = ++generation.current
    setSourceIndex(index)
    setBuffer(emptyBuffer())
    setError('')
    setStatus('')
    setHighlight(null)
    setLoading(true)
    stick.current = true
    try {
      const page = parseLogPage(await read('open', index))
      if (current !== generation.current) return
      setBuffer(appendPage(emptyBuffer(), page))
      setOlderAvailable(page.older)
      if (page.error) setError(page.error)
    } catch {
      if (current === generation.current) setError('Could not open this log.')
    } finally {
      if (current === generation.current) setLoading(false)
    }
  }, [read])

  const opened = useRef(false)
  useEffect(() => {
    if (!autoOpen || !active || opened.current || !sources?.length || sourceIndex !== null) return
    opened.current = true
    const live = sources.findIndex(entry => entry.group === 'live' && entry.follow)
    void open(live >= 0 ? live : sources.findIndex(entry => entry.follow) >= 0 ? sources.findIndex(entry => entry.follow) : 0)
  }, [autoOpen, active, sources, sourceIndex, open])

  // Follow: one request at a time, so a slow Bluetooth link is never asked for more than one page ahead.
  useEffect(() => {
    if (!active || !following || sourceIndex === null || loading || !sources?.[sourceIndex]?.follow) return
    const controller = new AbortController()
    const current = generation.current
    let timer: ReturnType<typeof setTimeout> | undefined
    const step = async () => {
      try {
        const page = parseLogPage(await read('follow', 0, controller.signal))
        if (controller.signal.aborted || current !== generation.current) return
        if (page.lines.length || page.skipped) setBuffer(previous => appendPage(previous, page))
        if (page.error) {
          setError(page.error)
          return
        }
        timer = setTimeout(() => void step(), followDelay(page))
      } catch {
        if (!controller.signal.aborted) {
          setError('Following stopped: the comma did not answer. Tap Follow to try again.')
          setFollowing(false)
        }
      }
    }
    timer = setTimeout(() => void step(), 300)
    return () => {
      controller.abort()
      clearTimeout(timer)
    }
  }, [active, following, sourceIndex, loading, sources, read])

  async function loadOlder() {
    const current = generation.current
    const element = list.current
    const height = element?.scrollHeight ?? 0
    setLoading(true)
    try {
      const page = parseLogPage(await read('older', 0))
      if (current !== generation.current) return
      setBuffer(previous => prependPage(previous, page.lines))
      setOlderAvailable(page.older)
      requestAnimationFrame(() => { if (element) element.scrollTop += element.scrollHeight - height })
    } catch {
      setError('Could not read earlier lines.')
    } finally {
      setLoading(false)
    }
  }

  const visible = useMemo(() => filterLines(buffer.lines, { levels, search }), [buffer, levels, search])
  const rendered = visible.length > RENDER_LIMIT ? visible.slice(-RENDER_LIMIT) : visible
  const matches = search.trim() ? visible.length : null
  const source = sourceIndex !== null ? sources?.[sourceIndex] ?? null : null
  const hasLevels = buffer.lines.some(line => line.level !== null)

  useEffect(() => {
    const element = list.current
    if (element && stick.current) element.scrollTop = element.scrollHeight
  }, [rendered.length, wrap])

  function scrolled() {
    const element = list.current
    if (element) stick.current = element.scrollHeight - element.scrollTop - element.clientHeight < 40
  }

  function toggleLevel(level: LogLevel) {
    setLevels(previous => {
      const next = new Set(previous)
      if (next.has(level)) next.delete(level)
      else next.add(level)
      return next
    })
  }

  function jumpTo() {
    if (!jump) return
    const [hours, minutes] = jump.split(':').map(Number)
    const lastTimed = [...buffer.lines].reverse().find(line => line.time !== null)
    const day = lastTimed?.time ? new Date(lastTimed.time * 1000) : new Date()
    day.setHours(hours, minutes, 0, 0)
    const target = lineAtTime(visible, day.getTime() / 1000)
    if (!target) {
      setStatus(olderAvailable ? 'That time is not loaded. Load earlier lines first.' : 'No lines with times are loaded.')
      return
    }
    stick.current = false
    setFollowing(false)
    setHighlight(target.id)
    requestAnimationFrame(() => list.current?.querySelector(`[data-line="${target.id}"]`)?.scrollIntoView({ block: 'center' }))
  }

  const exported = () => exportLines(visible, source?.label ?? 'log')

  async function copy() {
    try {
      await navigator.clipboard.writeText(exported())
      setStatus(`Copied ${visible.length.toLocaleString()} lines, redacted.`)
    } catch {
      setStatus('The clipboard is unavailable. Use Share.')
    }
  }

  async function share() {
    try {
      const name = (source?.id ?? 'log').replace(/[^\w.-]+/g, '-').slice(0, 60)
      if (await shareTextFile(`bluepilot-${name}.txt`, exported(), 'text/plain;charset=utf-8', 'Share log')) setStatus('Log exported, redacted.')
    } catch {
      setStatus('Could not export the log. You can still copy it.')
    }
  }

  const grouped = (sources ?? []).reduce<Partial<Record<LogGroup, { source: LogSource; index: number }[]>>>((all, entry, index) => {
    (all[entry.group] ??= []).push({ source: entry, index })
    return all
  }, {})

  return <div className="log-viewer">
    <div className="log-source-row">
      <label className="field log-source">Log
        <select value={sourceIndex ?? ''} disabled={!sources?.length} onChange={event => void open(Number(event.target.value))}>
          <option value="" disabled>{sources === null ? 'Finding logs…' : sources.length ? 'Choose a log' : 'No logs found'}</option>
          {(Object.keys(GROUP_LABELS) as LogGroup[]).filter(group => grouped[group]?.length).map(group =>
            <optgroup key={group} label={GROUP_LABELS[group]}>
              {grouped[group]?.map(({ source: entry, index }) => <option key={entry.id} value={index}>{entry.label}</option>)}
            </optgroup>)}
        </select>
      </label>
      <button type="button" className="secondary compact" disabled={loading} onClick={() => void loadSources()}>Rescan</button>
    </div>

    {source && <>
      <div className="log-toolbar">
        <button type="button" className={`compact${following ? '' : ' secondary'}`} aria-pressed={following}
                disabled={!source.follow} onClick={() => { setFollowing(value => !value); stick.current = true }}>
          {following ? 'Pause' : 'Follow'}
        </button>
        <input className="log-search" type="search" placeholder="Search" aria-label="Search this log" value={search}
               onChange={event => setSearch(event.target.value)} spellCheck={false} autoCapitalize="none" />
        <button type="button" className="secondary compact log-wrap" aria-pressed={wrap} onClick={() => setWrap(value => !value)}>Wrap</button>
      </div>
      <div className="log-toolbar">
        <div className="log-levels" role="group" aria-label="Levels">
          {LOG_LEVELS.map(level => <button key={level} type="button" className={`log-level level-${level}`} aria-pressed={levels.has(level)}
            title={LEVEL_LABELS[level]} disabled={!hasLevels} onClick={() => toggleLevel(level)}>{level}</button>)}
        </div>
        <label className="log-jump">
          <span className="visually-hidden">Jump to time</span>
          <input type="time" value={jump} onChange={event => setJump(event.target.value)} aria-label="Time to jump to" />
          <button type="button" className="secondary compact" disabled={!jump} onClick={jumpTo}>Go</button>
        </label>
      </div>
    </>}

    {source && <div ref={list} className={`log-lines${wrap ? ' wrap' : ''}`} role="log" aria-live="off" aria-label={source.label} tabIndex={0}
                    onScroll={scrolled}>
      {olderAvailable && <button type="button" className="secondary compact log-older" disabled={loading} onClick={() => void loadOlder()}>
        Load earlier lines
      </button>}
      {visible.length > RENDER_LIMIT && <p className="log-note">Showing the newest {RENDER_LIMIT.toLocaleString()} of {visible.length.toLocaleString()} lines.</p>}
      {rendered.map((line: ViewerLine) => <div key={line.id} data-line={line.id}
          className={`log-line${line.level ? ` level-${line.level}` : ''}${highlight === line.id ? ' target' : ''}`}>
        {line.time !== null && <time dateTime={new Date(line.time * 1000).toISOString()}>{timeFormat.format(line.time * 1000)}</time>}
        {line.level && <b className="log-badge">{line.level}</b>}
        <span className="log-text"><Highlighted text={line.text} search={search} /></span>
      </div>)}
      {!loading && rendered.length === 0 && <p className="log-note">{buffer.lines.length ? 'No lines match.' : 'No lines yet.'}</p>}
    </div>}

    {source && <div className="log-footer">
      <span>{matches !== null ? `${matches.toLocaleString()} matching · ` : ''}{buffer.lines.length.toLocaleString()} lines
        {buffer.dropped ? ` · ${buffer.dropped.toLocaleString()} older dropped` : ''}</span>
      <div className="button-row">
        <button type="button" className="secondary compact" disabled={!visible.length} onClick={() => void copy()}>Copy</button>
        <button type="button" className="secondary compact" disabled={!visible.length} onClick={() => void share()}>Share</button>
      </div>
    </div>}
    {loading && <p className="log-note" role="status">Reading…</p>}
    {status && <p className="log-note" role="status">{status}</p>}
    {error && <p className="error" role="alert">{error}</p>}
  </div>
}
