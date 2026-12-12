import type { TerminalFrame, TerminalLink } from './terminalProtocol'
import type { DiagnosticsLink } from './diagnosticsTransport'
import type { DeviceAction, DiagnosticsRead, LogLevel, LogSource } from './diagnosticsProtocol'

// Sample data for the demo. Nothing here talks to a comma.

const encoder = new TextEncoder()
const PROMPT = '\x1b[1;34mcomma\x1b[0m:\x1b[36m/data/openpilot\x1b[0m$ '
const MANAGER_SAMPLE = [
  '\x1b[32mmanager\x1b[0m starting python openpilot.selfdrive.ui.ui',
  '\x1b[32mmanager\x1b[0m starting process camerad',
  'pandad: connected to panda 0 (red panda), health ok',
  '\x1b[33mWARNING\x1b[0m thermald: memory temperature 61.2 C',
  'controlsd: lateral planner ready, model 2.4 ms',
  'ui: 20.0 fps, frame drops 0',
]

const COMMANDS: Record<string, string> = {
  help: 'Demo shell. Try: ls, uptime, df -h /data /, dmesg | tail -n 40, top -b -n 1 | head -n 20, clear',
  ls: '\x1b[1;34mbluepilot\x1b[0m  \x1b[1;34mcommon\x1b[0m  launch_openpilot.sh  \x1b[1;34mopenpilot\x1b[0m  SConstruct  \x1b[1;34mtools\x1b[0m',
  pwd: '/data/openpilot',
  uptime: ' 14:02:11 up 3:12,  1 user,  load average: 1.42, 1.18, 0.97',
  'df -h /data /': 'Filesystem      Size  Used Avail Use% Mounted on\n/dev/sda12       89G   41G   48G  46% /data\n/dev/sde12      9.8G  8.1G  1.7G  83% /',
  'dmesg | tail -n 40': '[ 1204.118211] usb 1-1: new high-speed USB device number 3 using xhci-hcd\n' +
    '[ 1204.302744] usb 1-1: New USB device found, idVendor=bbaa, idProduct=ddcc\n' +
    '[ 1210.551203] \x1b[33mwlan0: link quality degraded\x1b[0m\n[ 1288.900442] panda: heartbeat ok',
  'top -b -n 1 | head -n 20': '  PID USER  %CPU %MEM COMMAND\n 1452 comma 38.1  4.2 modeld\n 1398 comma 21.7  3.1 camerad\n' +
    ' 1519 comma 14.0  6.8 ui\n 1377 comma  6.2  1.1 pandad',
  'cat /data/params/d/IsOffroad; echo': '1',
  'git -C /data/openpilot log -1 --format="%h %d %s"': '4f3cf64 (HEAD -> bp-dev) Companion: hover states',
  'tmux attach -r -t comma': MANAGER_SAMPLE.join('\n') + '\n\x1b[2m[read-only attach: press Ctrl-B then d to detach]\x1b[0m',
}

export function createDemoTerminal(): TerminalLink {
  let pending = ''
  let line = ''
  let opened = 0
  let running = false
  const history: string[] = []
  let recall = 0
  const frame = (state: TerminalFrame['state']): TerminalFrame => {
    const output = encoder.encode(running ? pending : '')
    if (running) pending = ''
    return { state, output }
  }

  function run(command: string) {
    const text = command.trim()
    if (text) history.push(text)
    recall = history.length
    if (text === 'clear') return '\x1b[2J\x1b[H'
    if (!text) return ''
    const output = COMMANDS[text] ?? (text.startsWith('echo ') ? text.slice(5) : `bash: ${text.split(' ')[0]}: command not found in the demo`)
    return output.replace(/\n/g, '\r\n') + '\r\n'
  }

  function type(data: string) {
    let echo = ''
    for (let index = 0; index < data.length; index++) {
      const character = data[index]
      if (data.startsWith('\x1b[A', index) || data.startsWith('\x1bOA', index)) {
        if (recall > 0) {
          recall -= 1
          echo += '\b \b'.repeat(line.length) + history[recall]
          line = history[recall]
        }
        index += 2
      } else if (character === '\r') {
        echo += '\r\n' + run(line) + PROMPT
        line = ''
      } else if (character === '\x7f') {
        if (line) {
          line = line.slice(0, -1)
          echo += '\b \b'
        }
      } else if (character === '\x03') {
        echo += '^C\r\n' + PROMPT
        line = ''
      } else if (character === '\x1b') {
        index += data.slice(index + 1).search(/[A-Za-z~]/) + 1
      } else if (character >= ' ') {
        line += character
        echo += character
      }
    }
    pending += echo
  }

  return {
    pty: true,
    open: async () => {
      opened = Date.now()
      running = false
      pending = '\x1b[1mBluePilot Companion console\x1b[0m (demo)\r\nType \x1b[36mhelp\x1b[0m or run a snippet.\r\n\r\n' + PROMPT
      return frame('waiting')
    },
    poll: async () => {
      if (!running && Date.now() - opened > 1_200) running = true
      return frame(running ? 'running' : 'waiting')
    },
    send: async input => {
      type(new TextDecoder().decode(input))
      return frame('running').output
    },
    resize: async () => {},
    close: async () => { running = false },
  }
}

export const DEMO_LOG_SOURCES: LogSource[] = [
  { id: 'manager', label: 'Manager output', group: 'live', follow: true },
  { id: 'swaglog', label: 'swaglog (all processes)', group: 'openpilot', follow: true },
  { id: 'swaglog:manager', label: 'Manager (swaglog)', group: 'openpilot', follow: true },
  { id: 'swaglog:updated', label: 'Updater', group: 'openpilot', follow: true },
  { id: 'swaglog:athenad', label: 'athena', group: 'openpilot', follow: true },
  { id: 'swaglog:sunnylinkd', label: 'sunnylink', group: 'openpilot', follow: true },
  { id: 'kernel', label: 'Kernel (dmesg)', group: 'system', follow: true },
  { id: 'journal', label: 'System journal', group: 'system', follow: true },
  { id: 'unit:comma.service', label: 'comma', group: 'system', follow: true },
  { id: 'unit:bluepilot-bluetooth.service', label: 'bluepilot-bluetooth', group: 'system', follow: true },
  { id: 'crash:error.log', label: 'error.log', group: 'crashes', follow: true },
  { id: 'file:/tmp/bp_ui.log', label: 'bp_ui.log', group: 'bluepilot', follow: true },
]

const SWAGLOG: [LogLevel, string][] = [
  ['I', 'manager: starting process modeld'],
  ['D', 'pandad: can send queue 0'],
  ['I', 'athenad: upload queue empty'],
  ['W', 'hardwared: CPU 71.0 C, fan to 40%'],
  ['I', 'sunnylinkd: settings in sync'],
  ['E', 'uploader: upload of <dongle-id>|2026-12-09--10-02-11--4/qlog failed: timeout'],
  ['I', 'updated: no update available on bp-dev'],
  ['I', 'loggerd: segment 4 rotated'],
]
const KERNEL = ['usb 1-1: reset high-speed USB device', 'wlan0: roamed to a stronger access point', 'thermal: zone 4 trip cleared',
  'EXT4-fs (sda12): mounted filesystem with ordered data mode']

function sampleLine(source: string, step: number): [number, LogLevel | null, string] {
  const time = Math.round(Date.now() / 10) / 100 - 0.2
  if (source === 'manager') return [time, null, MANAGER_SAMPLE[step % MANAGER_SAMPLE.length]]
  if (source === 'kernel') return [time, step % 5 === 3 ? 'W' : 'I', `kernel: ${KERNEL[step % KERNEL.length]}`]
  if (source.startsWith('crash:') || source.startsWith('file:')) return [time, step % 4 === 0 ? 'E' : 'I', step % 4 === 0 ?
    'Traceback (most recent call last):\n  File "selfdrive/ui/ui.py", line 42, in main\nRuntimeError: demo exception' : `GET /api/status 200 (${step} ms)`]
  const daemon = source.split(':')[1]
  const entries = daemon ? SWAGLOG.filter(([, text]) => text.startsWith(daemon.replace(/d$/, ''))) : SWAGLOG
  const [level, text] = (entries.length ? entries : SWAGLOG)[step % (entries.length || SWAGLOG.length)]
  return [time, level, daemon ? text.slice(text.indexOf(': ') + 2) : text]
}

const DEMO_HEALTH = {
  revision: 1, offroad: true, uptime: 11_520, load: [1.42, 1.18, 0.97],
  processes: [
    { name: 'dmonitoringd', running: false, shouldBeRunning: true, exitCode: 1, pid: null, restarts: 1 },
    ...['camerad', 'controlsd', 'hardwared', 'loggerd', 'modeld', 'pandad', 'plannerd', 'sensord', 'ui', 'updated']
      .map((name, index) => ({ name, running: true, shouldBeRunning: true, exitCode: 0, pid: 1300 + index * 17, restarts: 0 })),
    { name: 'bp_route_places', running: true, shouldBeRunning: true, exitCode: 0, pid: 1512, restarts: 0 },
  ],
  device: {
    started: false, thermalStatus: 'ok', cpu: [12, 9, 14, 8, 0, 0, 0, 0], cpuTemp: [48.2, 47.9, 49.1, 48.6], gpuTemp: [44.1],
    memoryTemp: 46.5, maxTemp: 49.1, memoryPercent: 38, gpuPercent: 6, fanPercent: 15, powerDraw: 4.7, freeSpacePercent: 54.1,
    networkType: 'wifi', networkStrength: 'good', networkMetered: false,
  },
  fanRpm: 1840,
  pandas: [{
    type: 'redPanda', ignitionLine: false, ignitionCan: false, controlsAllowed: false, safetyModel: 'noOutput', faultStatus: 'none',
    faults: [], harness: 'normal', uptime: 11_490, voltage: 12.6, current: 0.31, heartbeatLost: false, rxOverflow: 0, txOverflow: 0,
    can: [0, 1, 2].map(bus => ({ bus, busOff: false, busOffCount: 0, errorWarning: false, errorPassive: false, receiveErrors: 0,
      transmitErrors: 0, totalErrors: bus === 1 ? 3 : 0, totalRx: 182_340 - bus * 40_000, totalTx: 9_120 - bus * 3_000, lastError: 'noChange' })),
  }],
  memory: { total: 7_800_000_000, available: 4_830_000_000 },
  network: { wifi: 'connected', address: '192.168.1.48', hotspotSupported: true },
  storage: [{ path: '/data', total: 95_000_000_000, free: 51_400_000_000 }, { path: '/', total: 10_500_000_000, free: 1_800_000_000 }],
  versions: { agnos: '12.8', bluepilot: '8.0.0', openpilot: '0.10.1', branch: 'bp-dev', commit: '4f3cf6449768', commitDate: '2026-12-09 09:12:44' },
  actions: { restart_openpilot: null, restart_ui: null, reboot: null, clear_crashes: null, restart_process: null },
  restartable: ['camerad', 'controlsd', 'dmonitoringd', 'hardwared', 'loggerd', 'modeld', 'pandad', 'plannerd', 'sensord', 'ui', 'updated'],
  vehicle: { brand: 'ford', fingerprint: 'FORD_F_150_MK14', fuzzy: false, longitudinal: true, steerControl: 'angle',
    radar: true, firmwareCount: 4, wheelbase: 3.69, steerRatio: 17, mass: 2948, vin: '1FTFW1E80PFA00000',
    firmware: [
      { ecu: 'abs', address: '0x760', version: 'ML34-2D053-EB', logging: false },
      { ecu: 'eps', address: '0x730', version: 'ML3V-14D003-BC', logging: false },
      { ecu: 'fwdCamera', address: '0x706', version: 'ML3T-14H102-ABT', logging: false },
      { ecu: 'fwdRadar', address: '0x764', version: 'ML3T-14D049-AL', logging: false },
    ] },
  calibration: { source: 'saved', status: 'calibrated', percent: 100, validBlocks: 20, roll: 0.4, pitch: 1.62, yaw: -0.71, height: 1.24,
    limits: { pitch: [-5.2, 9.74], yaw: [-3.96, 3.96] } },
  learned: { source: 'saved', steering: { valid: true, steerRatio: 16.42, stiffness: 0.982, angleOffset: -0.31 },
    torque: { valid: true, used: true, latAccelFactor: 2.41, latAccelOffset: 0.012, friction: 0.118, points: 1840, percent: 100 } },
  model: null,
}

const DEMO_PARAMS = [
  { key: 'AlwaysOnDM', value: 'false' }, { key: 'BPAnimateSteeringWheel', value: 'true' }, { key: 'CarParamsCache', hidden: true },
  { key: 'DisengageOnAccelerator', value: 'false' }, { key: 'DongleId', hidden: true }, { key: 'GitBranch', value: 'bp-dev' },
  { key: 'GitCommit', value: '4f3cf64497681d7c' }, { key: 'GithubSshKeys', hidden: true }, { key: 'IsMetric', value: 'false' },
  { key: 'IsOffroad', value: 'true' }, { key: 'LastGPSPosition', hidden: true }, { key: 'LiveParameters', bytes: 412 },
  { key: 'LongitudinalPersonality', value: '1' }, { key: 'OpenpilotEnabledToggle', value: 'true' }, { key: 'RecordFront', value: 'false' },
  { key: 'UpdaterCurrentDescription', value: 'BluePilot 8.0.0 / bp-dev / 4f3cf64 / Dec 09' }, { key: 'Version', value: '0.10.1' },
]

export function createDemoDiagnostics(): DiagnosticsLink {
  let source: string | null = null
  let step = 0
  let opened = 0
  let crashes = true

  async function read(kind: DiagnosticsRead, argument: number) {
    await new Promise(resolve => setTimeout(resolve, 120))
    if (kind === 'sources') return { revision: 1, sources: crashes ? DEMO_LOG_SOURCES : DEMO_LOG_SOURCES.filter(entry => entry.group !== 'crashes') }
    if (kind === 'open') {
      source = DEMO_LOG_SOURCES[argument]?.id ?? null
      if (!source) throw new Error('Read the log list first')
      opened = Date.now()
      step = 0
      const lines = Array.from({ length: 60 }, (_, index) => {
        const [, level, text] = sampleLine(source as string, index)
        return [Math.round(opened / 1000) - (60 - index) * 7, level, text]
      })
      step = 60
      return { source, lines, link: 'wifi', more: false, older: true, skipped: 0 }
    }
    if (kind === 'follow') {
      const count = 1 + (step % 3)
      const lines = Array.from({ length: count }, () => sampleLine(source ?? 'swaglog', step++))
      return { source, lines, link: 'wifi', more: false, skipped: 0 }
    }
    if (kind === 'older') {
      const lines = Array.from({ length: 30 }, (_, index) => {
        const [, level, text] = sampleLine(source ?? 'swaglog', index + 7)
        return [Math.round(opened / 1000) - (90 - index) * 7, level, text]
      })
      return { source, lines, link: 'wifi', older: false }
    }
    if (kind === 'health') return { ...DEMO_HEALTH, actions: { ...DEMO_HEALTH.actions, clear_crashes: crashes ? null : 'There are no crash logs.' } }
    if (kind === 'params') return { revision: 1, total: DEMO_PARAMS.length, offset: 0, params: DEMO_PARAMS, nextOffset: null }
    throw new Error('Unknown diagnostics command')
  }

  let armed: DeviceAction | null = null
  return {
    read,
    arm: async (action, index) => {
      armed = action
      const reason = action === 'clear_crashes' && !crashes ? 'There are no crash logs.' : null
      const process = action === 'restart_process' && index !== undefined ? DEMO_HEALTH.restartable[index] : undefined
      return reason ? { action, error: reason } : { action, token: 7, expiresIn: 20, ...(process ? { process } : {}) }
    },
    confirm: async () => {
      const action = armed ?? 'reboot'
      armed = null
      if (action === 'clear_crashes') crashes = false
      return { action, done: true, detail: action === 'clear_crashes' ? 'Removed 1 crash log (demo).' : 'Demo: the comma was not changed.' }
    },
    wifiGrant: async () => null,
    keepAlive: async () => {},
  }
}
