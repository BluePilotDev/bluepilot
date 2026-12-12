import { useCallback, useEffect, useRef, useState } from 'react'
import { Terminal } from '@xterm/xterm'
import { FitAddon } from '@xterm/addon-fit'
import '@xterm/xterm/css/xterm.css'
import './styles/console.css'
import type { TerminalFrame, TerminalLink, TerminalState } from './terminalProtocol'
import { clampFontSize, FONT_SIZES, KEY_BAR, keySequence, pinchFontSize, withControl } from './consoleKeys'
import type { ConsoleKey } from './consoleKeys'
import { ConsoleSnippets } from './ConsoleSnippets'
import { snippetInput } from './snippets'
import type { Snippet } from './snippets'
import { ScreenMessage } from './ScreenUI'
import { setConsoleShellOpen } from './consoleShell'

type ConsoleState = TerminalState | 'idle' | 'opening'
const FONT_KEY = 'companion-console-font'
const STATUS: Record<ConsoleState, string> = {
  idle: 'Not connected',
  opening: 'Requesting access…',
  waiting: 'Approve on the comma',
  running: 'Connected',
  closed: 'Closed',
  denied: 'Declined or expired',
  failed: 'Could not start',
}

function storedFont() {
  try {
    return clampFontSize(Number(localStorage.getItem(FONT_KEY) ?? FONT_SIZES.initial))
  } catch {
    return FONT_SIZES.initial
  }
}

function themeColors() {
  const style = getComputedStyle(document.documentElement)
  const read = (name: string, fallback: string) => style.getPropertyValue(name).trim() || fallback
  return {
    background: read('--surface-sunken', '#060d1c'), foreground: read('--text', '#edf3ff'), cursor: read('--accent', '#6cc2ff'),
    cursorAccent: read('--surface-sunken', '#060d1c'), selectionBackground: '#4f8dff66',
    black: '#0b1426', red: read('--rose', '#ff9db2'), green: read('--mint', '#6fe0b8'), yellow: read('--gold', '#f8c77e'),
    blue: read('--accent-strong', '#4f8dff'), magenta: read('--periwinkle', '#a9b8ff'), cyan: read('--accent', '#6cc2ff'), white: '#dbe6fb',
    brightBlack: '#5a6f93', brightRed: '#ffb8c7', brightGreen: '#9cf0d2', brightYellow: '#ffdca6', brightBlue: '#8fb5ff',
    brightMagenta: '#c7d1ff', brightCyan: '#9ed8ff', brightWhite: '#ffffff',
  }
}

const sleep = (ms: number, signal: AbortSignal) => new Promise<void>((resolve, reject) => {
  const timer = setTimeout(resolve, ms)
  signal.addEventListener('abort', () => { clearTimeout(timer); reject(signal.reason) }, { once: true })
})

export function ConsoleScreen({ link, demo }: { link: TerminalLink | null; demo: boolean }) {
  const host = useRef<HTMLDivElement>(null)
  const term = useRef<Terminal | null>(null)
  const fit = useRef<FitAddon | null>(null)
  const session = useRef<AbortController | null>(null)
  // The connection the open shell runs on, and whether to open a new one on the connection that replaced it
  const sessionLink = useRef<TerminalLink | null>(null)
  const reopen = useRef(false)
  const startRef = useRef<() => Promise<void>>(async () => {})
  const queue = useRef('')
  const sending = useRef(false)
  const lastInput = useRef(0)
  const resume = useRef(false)
  const ctrl = useRef(false)
  const linkRef = useRef(link)
  const [state, setState] = useState<ConsoleState>('idle')
  const [ctrlLatched, setCtrlLatched] = useState(false)
  const [fontSize, setFontSize] = useState(storedFont)
  const [notice, setNotice] = useState('')
  const [snippetsOpen, setSnippetsOpen] = useState(false)
  linkRef.current = link
  const stateRef = useRef(state)
  stateRef.current = state

  const write = useCallback((output: Uint8Array) => {
    if (output.length) term.current?.write(output)
  }, [])

  const flush = useCallback(async () => {
    const current = linkRef.current, signal = session.current?.signal
    if (sending.current || !current || !signal || signal.aborted || stateRef.current !== 'running') return
    sending.current = true
    try {
      while (queue.current && !signal.aborted) {
        const data = queue.current
        queue.current = ''
        lastInput.current = Date.now()
        write(await current.send(new TextEncoder().encode(data), signal))
      }
    } catch {
      if (!signal.aborted) setNotice('The comma did not receive that input.')
    } finally {
      sending.current = false
    }
  }, [write])

  const type = useCallback((data: string) => {
    queue.current += data
    void flush()
  }, [flush])

  const start = useCallback(async () => {
    const current = linkRef.current, terminal = term.current
    if (!current || !terminal || session.current) return
    const controller = new AbortController()
    session.current = controller
    sessionLink.current = current
    const { signal } = controller
    queue.current = ''
    setNotice('')
    setState('opening')
    try {
      fit.current?.fit()
      let frame: TerminalFrame = await current.open(signal, { rows: terminal.rows, columns: terminal.cols })
      let idle = 0
      while (!signal.aborted) {
        write(frame.output)
        setState(frame.state)
        if (frame.state === 'running') resume.current = true
        if (frame.state !== 'waiting' && frame.state !== 'running') break
        if (frame.state === 'running') void flush()
        // Poll at once while output is streaming, quickly after typing, and back off while the shell is idle.
        const busy = frame.output.length >= 400
        idle = frame.output.length ? 0 : idle + 1
        const typedRecently = Date.now() - lastInput.current < 1_500
        await sleep(frame.state === 'waiting' ? 500 : busy ? 0 : typedRecently ? 80 : Math.min(700, 150 + idle * 60), signal)
        frame = await current.poll(signal)
      }
      if (frame.state === 'closed') {
        resume.current = false
        terminal.write('\r\n\x1b[2m[The comma ended the shell. It ends one after 10 minutes, or when the app stops asking for output for 8 s.]\x1b[0m\r\n')
      }
    } catch {
      if (!signal.aborted) {
        setNotice('The Bluetooth console disconnected.')
        setState('closed')
      }
    } finally {
      await current.close().catch(() => {})
      if (session.current === controller) {
        session.current = null
        sessionLink.current = null
      }
      const next = linkRef.current
      if (reopen.current && next && next !== current && !document.hidden) {
        reopen.current = false
        terminal.write('\r\n\x1b[2m[Connection changed. Opening a new shell…]\x1b[0m\r\n')
        void startRef.current()
      } else {
        reopen.current = false
        if (signal.aborted && stateRef.current !== 'idle') setState('closed')
      }
    }
  }, [flush, write])
  startRef.current = start

  // The comma ends a shell with the session it was opened on: while one is open, the app stays on that connection.
  useEffect(() => {
    setConsoleShellOpen(state === 'opening' || state === 'waiting' || state === 'running')
  }, [state])
  useEffect(() => () => setConsoleShellOpen(false), [])

  const stop = useCallback((keepResume = false) => {
    if (!keepResume) resume.current = false
    session.current?.abort()
  }, [])

  // The terminal emulator lives as long as the screen.
  useEffect(() => {
    const element = host.current
    if (!element) return
    const terminal = new Terminal({
      fontSize: storedFont(), fontFamily: 'ui-monospace, SFMono-Regular, Menlo, Consolas, monospace', scrollback: 5_000,
      cursorBlink: true, convertEol: false, allowProposedApi: false, theme: themeColors(), macOptionIsMeta: true,
      screenReaderMode: false,
    })
    const fitter = new FitAddon()
    terminal.loadAddon(fitter)
    terminal.open(element)
    term.current = terminal
    fit.current = fitter
    fitter.fit()
    const data = terminal.onData(text => {
      if (ctrl.current) {
        text = withControl(text)
        ctrl.current = false
        setCtrlLatched(false)
      }
      type(text)
    })
    let resizeTimer: ReturnType<typeof setTimeout> | undefined
    const resized = terminal.onResize(size => {
      clearTimeout(resizeTimer)
      resizeTimer = setTimeout(() => {
        const signal = session.current?.signal
        if (signal && stateRef.current === 'running') void linkRef.current?.resize?.({ rows: size.rows, columns: size.cols }, signal).catch(() => {})
      }, 250)
    })
    const observer = new ResizeObserver(() => { try { fitter.fit() } catch { /* hidden */ } })
    observer.observe(element)
    return () => {
      clearTimeout(resizeTimer)
      observer.disconnect()
      data.dispose()
      resized.dispose()
      session.current?.abort()
      terminal.dispose()
      term.current = null
    }
  }, [type])

  useEffect(() => {
    if (!term.current) return
    term.current.options.fontSize = fontSize
    try { fit.current?.fit() } catch { /* hidden */ }
    try { localStorage.setItem(FONT_KEY, String(fontSize)) } catch { /* private mode */ }
  }, [fontSize])

  // Leaving the app ends the shell; coming back opens a new one if one was running.
  useEffect(() => {
    const visibility = () => {
      if (document.hidden) {
        if (session.current) stop(true)
      } else if (resume.current && linkRef.current && !session.current) {
        term.current?.write('\r\n\x1b[2m[Reconnecting…]\x1b[0m\r\n')
        void start()
      }
    }
    document.addEventListener('visibilitychange', visibility)
    return () => document.removeEventListener('visibilitychange', visibility)
  }, [start, stop])

  // A new connection (after a drop, or Bluetooth moving to Wi-Fi) resumes the console the same way.
  useEffect(() => {
    if (!link) {
      session.current?.abort()
      return
    }
    if (session.current && sessionLink.current !== link) {
      // The old connection's shell ends with it: close this one and open a new shell on the new connection.
      reopen.current = true
      session.current.abort()
    } else if (resume.current && !session.current && !document.hidden) {
      term.current?.write('\r\n\x1b[2m[Reconnected]\x1b[0m\r\n')
      void start()
    }
  }, [link, start])

  // Pinch to zoom on the terminal.
  useEffect(() => {
    const element = host.current
    if (!element) return
    let pinch: { distance: number; size: number } | null = null
    const distance = (event: TouchEvent) => Math.hypot(event.touches[0].clientX - event.touches[1].clientX,
      event.touches[0].clientY - event.touches[1].clientY)
    const begin = (event: TouchEvent) => {
      if (event.touches.length === 2) pinch = { distance: distance(event), size: term.current?.options.fontSize ?? FONT_SIZES.initial }
    }
    const move = (event: TouchEvent) => {
      if (!pinch || event.touches.length !== 2) return
      event.preventDefault()
      setFontSize(pinchFontSize(pinch.size, pinch.distance, distance(event)))
    }
    const end = (event: TouchEvent) => { if (event.touches.length < 2) pinch = null }
    element.addEventListener('touchstart', begin, { passive: true })
    element.addEventListener('touchmove', move, { passive: false })
    element.addEventListener('touchend', end)
    return () => {
      element.removeEventListener('touchstart', begin)
      element.removeEventListener('touchmove', move)
      element.removeEventListener('touchend', end)
    }
  }, [])

  function pressKey(key: ConsoleKey) {
    type(keySequence(key, term.current?.modes.applicationCursorKeysMode ?? false))
    term.current?.focus()
  }

  function toggleCtrl() {
    ctrl.current = !ctrl.current
    setCtrlLatched(ctrl.current)
    term.current?.focus()
  }

  async function copy() {
    const text = term.current?.getSelection() ?? ''
    if (!text) {
      setNotice('Select text in the console first: press and drag, or double-tap a word.')
      return
    }
    try {
      await navigator.clipboard.writeText(text)
      setNotice('Copied.')
    } catch {
      setNotice('The clipboard is unavailable.')
    }
  }

  async function paste() {
    try {
      const text = await navigator.clipboard.readText()
      if (text) term.current?.paste(text)
    } catch {
      setNotice('Allow clipboard access to paste.')
    }
    term.current?.focus()
  }

  function run(snippet: Snippet) {
    if (stateRef.current !== 'running') return
    type(snippetInput(snippet))
    term.current?.focus()
  }

  const running = state === 'running'
  const active = state === 'opening' || state === 'waiting' || running
  // Keep the key bar's buttons from taking focus away from the terminal's keyboard.
  const keep = (event: React.PointerEvent) => event.preventDefault()

  return <section className="console-screen" aria-labelledby="console-title">
    <div className="console-heading">
      <div>
        <h2 id="console-title">Console</h2>
        <p className="console-meta">
          <span className={`console-dot ${running ? 'on' : state === 'waiting' || state === 'opening' ? 'wait' : ''}`} aria-hidden="true" />
          <span role="status">{STATUS[state]}</span>
          <span className="console-link">{link ? `Bluetooth${link.pty ? '' : ' · basic'}` : 'Offline'}</span>
        </p>
      </div>
      <div className="console-heading-actions">
        {active ? <button className="secondary compact" type="button" onClick={() => stop()}>Close</button> :
          <button className="compact" type="button" disabled={!link} onClick={() => void start()}>
            {state === 'idle' ? 'Open console' : 'New shell'}
          </button>}
      </div>
    </div>
    {!link && <ScreenMessage title={demo ? 'Console unavailable' : 'Connect to a parked comma'}>
      <p>The console needs a paired comma that is parked, with Bluetooth connected.</p>
    </ScreenMessage>}
    {link && !link.pty && <p className="console-note">This comma runs a basic terminal. Update BluePilot on the comma for colors, full-screen programs and resizing.</p>}
    {state === 'waiting' && <ScreenMessage title="Approve on the comma" kind="warning">
      <p>Choose <strong>Allow once</strong> or <strong>Always allow</strong> on the comma’s screen within 45 seconds.</p>
    </ScreenMessage>}
    <div className={`console-terminal${running ? '' : ' inactive'}`} ref={host} aria-label="Terminal" />
    <div className="console-keys" role="toolbar" aria-label="Terminal keys">
      <button type="button" className={`console-key${ctrlLatched ? ' latched' : ''}`} aria-pressed={ctrlLatched} disabled={!running}
              onPointerDown={keep} onClick={toggleCtrl}>Ctrl</button>
      {KEY_BAR.map(({ key, label, name }) => <button key={key} type="button" className="console-key" aria-label={name}
        disabled={!running} onPointerDown={keep} onClick={() => pressKey(key)}>{label}</button>)}
    </div>
    <div className="console-tools">
      <div className="console-font" role="group" aria-label="Font size">
        <button type="button" className="secondary compact" aria-label="Smaller text" disabled={fontSize <= FONT_SIZES.min}
                onClick={() => setFontSize(size => clampFontSize(size - FONT_SIZES.step))}>A−</button>
        <span>{fontSize}px</span>
        <button type="button" className="secondary compact" aria-label="Larger text" disabled={fontSize >= FONT_SIZES.max}
                onClick={() => setFontSize(size => clampFontSize(size + FONT_SIZES.step))}>A+</button>
      </div>
      <button type="button" className="secondary compact" onClick={() => void copy()}>Copy</button>
      <button type="button" className="secondary compact" disabled={!running} onClick={() => void paste()}>Paste</button>
      <button type="button" className="secondary compact" onClick={() => term.current?.clear()}>Clear</button>
      <button type="button" className="secondary compact" aria-expanded={snippetsOpen} onClick={() => setSnippetsOpen(open => !open)}>
        {snippetsOpen ? 'Done' : 'Edit snippets'}
      </button>
    </div>
    {notice && <p className="console-note" role="status">{notice}</p>}
    <ConsoleSnippets open={snippetsOpen} running={running} onRun={run} />
  </section>
}
