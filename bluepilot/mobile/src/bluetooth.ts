import { BleClient } from '@capacitor-community/bluetooth-le'
import { KeychainAccess, SecureStorage } from '@aparajita/capacitor-secure-storage'
import { CHARACTERISTIC, MAX_CLIP_BYTES, parsePairingCode, readDocument, startSession, supportsDiagnostics, supportsMaps, supportsParkedHotspotPolling, supportsPhoneName, supportsRepairs, supportsSubmodules,
  supportsRouteRefresh, supportsStorageReport, supportsTerminal, supportsTerminalPty } from './protocol'
import { concatOutput, inputChunks, LEGACY_INPUT_LIMIT, openArgument, parseTerminalFrame, PTY_INPUT_LIMIT, TERMINAL_CLOSE, TERMINAL_INPUT,
  TERMINAL_OPEN, TERMINAL_POLL, TERMINAL_RESIZE, windowArgument } from './terminalProtocol'
import type { TerminalLink } from './terminalProtocol'
import { actionArgument, DIAGNOSTICS, parseActionResult, parseArmed, parseWifiGrant } from './diagnosticsProtocol'
import type { DiagnosticsLink } from './diagnosticsTransport'
import { CAMERAS, parseSubmodules } from './companionApi'
import { createHotspot, waitForWifiReply } from './hotspot'
import { holdSessionFor } from './sessionHolds'
import { modelSlotArgument, parseModelPage, parseModelsStatus } from './models'
import type { ModelSlot } from './models'
import { parseAcceleratorDiagnostics } from './bigModelDiagnostics'
import { parseAcceleratorOverview } from './acceleratorOverview'
import { clearPhoneSupportHistory, parseCompanionSupport } from './companionSupport'
import { canRestoreInactive, mergeSettingsState, parseSettings, parseSettingsIndex, parseSettingsPanel, settingsItems, settingsWrite,
  SettingsChanged, parseDrivingSettings, mergeDrivingState, drivingWrite } from './deviceSettings'
import { parseRouteSearchPage } from './routeCatalog'
import { mapsReply, parseMapsStatus, regionRequest } from './maps'
import { parseRepairArmed, parseRepairReply, parseRepairs, repairArgument, REPAIRS } from './repairs'
import type { RepairsLink } from './repairs'
import type { MapRegion, MapsAction } from './maps'
import { parseRecordingRemoval, parseRouteStorageReview, parseStorageReport } from './companionStorage'
import { parseLiveSnapshot } from './liveTelemetry'
import type { LiveSnapshot } from './liveTelemetry'
import { parseCameraGrant } from './cameraSignaling'
import type { CameraGrant } from './cameraSignaling'
import type {
  Camera, CatalogRoute, ClipTelemetry, DeviceStatus, RouteFilter, RouteOverview, RoutePage, RouteTimingPage, SoftwareAction, SoftwareSnapshot,
  RouteLogFile, RouteLogKind,
} from './companionApi'
import type { ClipDownload } from './downloads'
import type { DeviceSetting, DrivingSetting, DrivingSettings, SettingsCatalog, SettingValue } from './deviceSettings'
import type { ClipPart, ClipRange, DriveClipRange, ExportJob } from './companionApi'

function thumbnailImage(jpeg: unknown) {
  if (jpeg === null) return null
  if (typeof jpeg !== 'string' || jpeg.length > 3200 || !/^\/9j\/[A-Za-z0-9+/]*={0,2}$/.test(jpeg)) {
    throw new Error('Invalid route thumbnail.')
  }
  return 'data:image/jpeg;base64,' + jpeg
}

const TRIM_CAMERA_COMMAND: Record<Camera, number> = { lq: 34, front: 37, wide: 38, driver: 39 }

function parseRouteLogFile(kind: RouteLogKind, value: unknown): RouteLogFile {
  const file = value as RouteLogFile | null
  if (!file || ![kind, `${kind}.zst`, `${kind}.bz2`].includes(file.name) ||
      !Number.isSafeInteger(file.bytes) || file.bytes <= 0 || file.bytes > MAX_CLIP_BYTES) {
    throw new Error('Invalid route log details from the comma.')
  }
  return { name: file.name, bytes: file.bytes }
}

function clipEndpoint(part: ClipPart, frame: number) {
  if (!Number.isInteger(part.number) || part.number < 0 || part.number >= 2 ** 13 ||
      !Number.isInteger(frame) || frame < 0 || frame >= 2048) throw new Error('Invalid clip endpoint.')
  return part.number * 2048 + frame
}

const SAVED_DEVICE = 'companion-paired-device'
export type SavedDevice = { service: string; secret: string }
let initialized: Promise<void> | undefined
const radioListeners = new Set<(enabled: boolean) => void>()

export class BluetoothOff extends Error {}

export function watchBluetoothRadio(listener: (enabled: boolean) => void) {
  radioListeners.add(listener)
  return () => { radioListeners.delete(listener) }
}

function initializeBluetooth() {
  return initialized ??= BleClient.initialize({ androidNeverForLocation: true }).then(() => {
    void BleClient.startEnabledNotifications(enabled => {
      for (const listener of radioListeners) listener(enabled)
    }).catch(() => {})
  }).catch(error => {
    initialized = undefined
    throw error
  })
}

async function discover(service: string, reconnect: boolean, signal: AbortSignal) {
  signal.throwIfAborted()
  let timeout: ReturnType<typeof setTimeout> | undefined
  let cancel: (() => void) | undefined
  try {
    return await new Promise<string>((resolve, reject) => {
      cancel = () => reject(signal.reason)
      signal.addEventListener('abort', cancel, { once: true })
      timeout = setTimeout(() => reject(new Error(reconnect ? 'The saved comma is out of reach.' :
        'Pairing window unavailable. Open a new QR on the comma.')), 12_000)
      void BleClient.requestLEScan({ services: [service] }, result => resolve(result.device.deviceId)).catch(reject)
    })
  } finally {
    if (cancel) signal.removeEventListener('abort', cancel)
    clearTimeout(timeout)
    await BleClient.stopLEScan().catch(() => {})
  }
}

function isSavedDevice(value: unknown): value is SavedDevice {
  if (!value || typeof value !== 'object' || !('secret' in value) || !('service' in value)) return false
  return typeof value.secret === 'string' && /^[a-f0-9]{64}$/.test(value.secret) &&
    typeof value.service === 'string' && /^[a-f0-9]{8}-(?:[a-f0-9]{4}-){3}[a-f0-9]{12}$/.test(value.service)
}

export async function savedDevice() {
  const value: unknown = await SecureStorage.get(SAVED_DEVICE, false, false)
  return isSavedDevice(value) ? value : null
}

export async function forgetSavedDevice() {
  await SecureStorage.remove(SAVED_DEVICE, false)
  clearPhoneSupportHistory()
}

export type CompanionConnection = Extract<DeviceLink, { mode: 'parked' }>
export type DeviceLink = Awaited<ReturnType<typeof openConnection>>
export type LiveConnection = {
  mode: 'live'
  identity: string
  transport: SessionTransport['kind']
  ping: () => Promise<void>
  disconnect: () => Promise<void>
  getLiveSnapshot: () => Promise<LiveSnapshot>
  openCamera: (signal: AbortSignal) => Promise<CameraGrant>
  openCameraHotspot: (signal: AbortSignal) => Promise<CameraGrant>
  closeCamera: () => Promise<void>
  /** The settings the comma applies while driving (live ops 5 and 7). */
  getDrivingSettings: (signal?: AbortSignal) => Promise<DrivingSettings>
  /** Writes one of them (live op 6, or 8 once the driver confirmed it); resolves to every driving setting's new state. */
  setDrivingSetting: (settings: DrivingSettings, setting: DrivingSetting, value: SettingValue, confirmed?: boolean) => Promise<DrivingSettings>
}

/** The byte channel a Companion session runs over: one write, then one read with its reply. */
export type SessionTransport = {
  kind: 'ble' | 'wifi'
  connect: (lost: () => void) => Promise<void>
  write: (value: Uint8Array, timeout?: number) => Promise<void>
  read: (timeout?: number) => Promise<Uint8Array>
  disconnect: () => Promise<void>
  mtu: () => Promise<number>
}

async function bluetoothTransport(service: string, reconnect: boolean, signal: AbortSignal): Promise<SessionTransport> {
  await initializeBluetooth()
  signal.throwIfAborted()
  if (!(await BleClient.isEnabled())) throw new BluetoothOff('Turn on Bluetooth to connect to the comma.')
  const device = await discover(service, reconnect, signal)
  signal.throwIfAborted()
  return {
    kind: 'ble',
    connect: lost => BleClient.connect(device, lost, { timeout: 8_000 }),
    write: (value, timeout) => BleClient.write(device, service, CHARACTERISTIC,
      new DataView(value.buffer, value.byteOffset, value.byteLength), timeout === undefined ? undefined : { timeout }),
    read: async timeout => {
      const data = await BleClient.read(device, service, CHARACTERISTIC, timeout === undefined ? undefined : { timeout })
      return new Uint8Array(data.buffer, data.byteOffset, data.byteLength)
    },
    disconnect: () => BleClient.disconnect(device),
    mtu: () => BleClient.getMtu(device),
  }
}

async function openConnection(service: string, secret: Uint8Array, reconnect: boolean, onDisconnect: () => void, signal: AbortSignal,
  transport?: SessionTransport) {
  const link = transport ?? await bluetoothTransport(service, reconnect, signal)
  signal.throwIfAborted()
  let hotspot: ReturnType<typeof createHotspot> | undefined
  let closed = false
  let ready = false
  let disconnecting: Promise<void> | undefined

  // Releases the hold an armed diagnostics action keeps on this session (sessionHolds.ts).
  let releaseArmed: (() => void) | null = null

  function close() {
    if (closed) return
    closed = true
    releaseArmed?.()
    releaseArmed = null
    hotspot?.lost()
    if (ready) onDisconnect()
  }

  function disconnect() {
    close()
    return disconnecting ??= link.disconnect()
  }

  function requireLink() {
    if (closed) throw new Error('The comma disconnected.')
  }

  function publish<T>(link: T) {
    signal.throwIfAborted()
    requireLink()
    ready = true
    return link
  }

  async function write(value: Uint8Array, timeout?: number) {
    requireLink()
    await link.write(value, timeout)
    requireLink()
  }

  async function read(timeout?: number) {
    requireLink()
    const data = await link.read(timeout)
    requireLink()
    return data
  }

  try {
    await link.connect(close)
    signal.throwIfAborted()
    const challenge = reconnect ? await read() : undefined
    const live = challenge?.length === 17 && challenge[0] === 1
    const cipher = startSession(secret, crypto.getRandomValues(new Uint8Array(8)), challenge, live)
    signal.throwIfAborted()
    await write(cipher.proof)
    const hello = cipher.decode(0, await read())
    if (live && (hello.length !== 1 || hello[0] !== 1)) throw new Error('Unsupported live Bluetooth profile.')
    let sequence = 0
    let pending = Promise.resolve()

    async function exchange(operation: number, argument: number, timeout?: number, payload?: Uint8Array) {
      const current = ++sequence
      await write(cipher.command(current, operation, argument, payload), timeout)
      return cipher.decode(current, await read(timeout))
    }

    function enqueue<T>(work: () => Promise<T>) {
      const response = pending.then(work)
      pending = response.then(() => {}, () => {})
      return response
    }

    const command = (operation: number, argument: number) => enqueue(() => exchange(operation, argument))
    const ping = async () => { await enqueue(() => exchange(0, 0, 3_000)) }
    if (live) {
      const stopCamera = async () => { await command(3, 0) }
      const readCamera = async (operation: number) => JSON.parse(new TextDecoder().decode(await command(operation, 0))) as unknown
      const cameraHotspot = hotspot = createHotspot(signal => waitForWifiReply(() => readCamera(4), signal, 'pending'), stopCamera)
      const liveLink: LiveConnection = {
        mode: 'live', identity: service, transport: link.kind,
        ping,
        disconnect,
        getLiveSnapshot: () => enqueue(async () => {
          const reply = await exchange(1, 0, 1200)
          return parseLiveSnapshot(JSON.parse(new TextDecoder().decode(reply)), sequence)
        }),
        openCamera: async signal => parseCameraGrant(await waitForWifiReply(() => readCamera(2), signal, 'wifi_restoring')),
        openCameraHotspot: cameraHotspot.joinCamera,
        closeCamera: cameraHotspot.close,
        getDrivingSettings: signal => enqueue(async () => parseDrivingSettings(
          await readDocument(offset => exchange(offset === 0 ? 5 : 7, offset, 3000), signal))),
        setDrivingSetting: (settings, setting, value, confirmed = false) => enqueue(async () => {
          const { operation, handle, payload } = drivingWrite(setting, value, confirmed)
          const reply = await readDocument(offset => offset === 0 ? exchange(operation, handle, 3000, payload) : exchange(7, offset, 3000))
          return mergeDrivingState(settings, reply)
        }),
      }
      return publish(liveLink)
    }
    const readPaged = (operation: number, argument: number, signal?: AbortSignal) =>
      readDocument(offset => offset === 0 ? exchange(operation, argument) : exchange(11, offset), signal)
    const document = (operation: number, argument: number, signal?: AbortSignal) =>
      enqueue(() => readPaged(operation, argument, signal))
    let settingsCatalog: SettingsCatalog | null = null
    let routeSearch: boolean | null = null
    let routeMtu: number | null = null

    async function fetchRoutes(offset: number) {
      const page = JSON.parse(new TextDecoder().decode(await exchange(4, offset))) as RoutePage
      routeSearch = page.search === true
      return { ...page, routes: page.routes.map((route, index) =>
        ({ ...route, catalogIndex: offset + index, thumbnailSupported: page.thumbnails === true })) }
    }

    if (!reconnect) {
      signal.throwIfAborted()
      const paired: unknown = JSON.parse(new TextDecoder().decode(await command(6, 0)))
      if (!isSavedDevice(paired) || paired.service !== service) throw new Error('Could not save the Bluetooth pairing.')
      await SecureStorage.set(SAVED_DEVICE, paired, false, false, KeychainAccess.whenUnlockedThisDeviceOnly)
    }

    const pollHotspot = supportsParkedHotspotPolling(hello)
    const readWifi = async (operation: number, signal: AbortSignal) => JSON.parse(new TextDecoder().decode(await enqueue(() => {
      signal.throwIfAborted()
      return exchange(operation, pollHotspot ? 1 : 0, pollHotspot ? 5_000 : 23_000)
    })))
    const media = hotspot = createHotspot(async signal => {
      try {
        return pollHotspot ? await waitForWifiReply(() => readWifi(26, signal), signal, 'pending') : await readWifi(26, signal)
      } catch {
        signal.throwIfAborted()
        throw new Error('The comma could not start Wi-Fi over Bluetooth. Check the connection and BluePilot version.')
      }
    }, async () => {
      if (pollHotspot) {
        const signal = new AbortController().signal
        await waitForWifiReply(() => readWifi(27, signal), signal, 'pending')
      } else {
        await command(27, 0)
      }
    })

    const pty = supportsTerminalPty(hello)
    const terminalFrame = (operation: number, argument: number, signal: AbortSignal, timeout = 6_000, payload?: Uint8Array) =>
      enqueue(async () => {
        signal.throwIfAborted()
        return parseTerminalFrame(await exchange(operation, argument, timeout, payload), pty)
      })
    const terminal: TerminalLink = {
      pty,
      open: (signal, size) => terminalFrame(TERMINAL_OPEN, pty ? openArgument(size) : 0, signal),
      poll: signal => terminalFrame(TERMINAL_POLL, 0, signal),
      send: async (input, signal) => {
        signal.throwIfAborted()
        routeMtu ??= await link.mtu().catch(() => 23)
        const chunkSize = Math.max(0, Math.min(pty ? PTY_INPUT_LIMIT : LEGACY_INPUT_LIMIT, Math.floor(routeMtu) - 23))
        const output: Uint8Array[] = []
        // With no room for a payload, each byte travels in the argument as its value plus one.
        for (const chunk of inputChunks(input, chunkSize || 1)) {
          const frame = await terminalFrame(TERMINAL_INPUT, chunkSize ? 0 : chunk[0] + 1, signal, 3_000, chunkSize ? chunk : undefined)
          if (frame.state !== 'running') throw new Error('The terminal is closed.')
          output.push(frame.output.slice())
        }
        return concatOutput(output)
      },
      ...(pty ? { resize: async (size, signal) => { await terminalFrame(TERMINAL_RESIZE, windowArgument(size), signal, 3_000) } } :
        {}) as Pick<TerminalLink, 'resize'>,
      close: async () => { await enqueue(() => exchange(TERMINAL_CLOSE, 0, 3_000)) },
    }

    const diagnosticsDocument = (operation: number, argument: number, signal?: AbortSignal) =>
      enqueue(() => readDocument(offset => offset === 0 ? exchange(operation, argument, 8_000) : exchange(11, offset, 4_000), signal))
    // An armed action's token is good only on this session: hold it on its transport until the confirm.
    const diagnostics: DiagnosticsLink = {
      read: (kind, argument, signal) => diagnosticsDocument(DIAGNOSTICS[kind], argument, signal),
      arm: async (action, process) => {
        const reply = parseArmed(await diagnosticsDocument(DIAGNOSTICS.arm, actionArgument(action, process)))
        if ('token' in reply) {
          releaseArmed?.()
          releaseArmed = holdSessionFor(60_000)
        }
        return reply
      },
      confirm: async token => {
        try {
          return parseActionResult(await diagnosticsDocument(DIAGNOSTICS.confirm, token))
        } finally {
          releaseArmed?.()
          releaseArmed = null
        }
      },
      wifiGrant: async signal => parseWifiGrant(await diagnosticsDocument(DIAGNOSTICS.wifi, 0, signal)),
      keepAlive: ping,
    }

    return publish({
      mode: 'parked' as const,
      identity: service,
      transport: link.kind,
      hotspot: media,
      ping,
      ...(supportsTerminal(hello) ? { terminal } : {}),
      ...(supportsDiagnostics(hello) ? { diagnostics } : {}),
      ...(supportsPhoneName(hello) ? {
        setPhoneName: async (name: string) => {
          await enqueue(() => exchange(76, 0, undefined, new TextEncoder().encode(name.trim().slice(0, 40))))
        },
      } : {}),
      getSettings: (signal?: AbortSignal, refreshCatalog = false) => enqueue(async () => {
        const catalog = settingsCatalog
        if (catalog && !refreshCatalog) {
          settingsCatalog = mergeSettingsState(catalog, await readPaged(61, 0, signal))
          return settingsCatalog
        }
        // The index, then each panel of the catalog that index read built on the comma
        const index = parseSettingsIndex(await readPaged(17, 0, signal))
        const panels = []
        for (const [number, panel] of index.panels.entries()) {
          panels.push({ ...panel, sections: parseSettingsPanel(await readPaged(17, number + 1, signal), panel.id) })
        }
        settingsCatalog = parseSettings({ ...index, panels })
        return settingsCatalog
      }),
      setSetting: (setting: DeviceSetting, value: SettingValue, restoring = false) => enqueue(async () => {
        const catalog = settingsCatalog
        if (catalog?.writeRevision === undefined) throw new SettingsChanged(`${setting.label} changed on the comma.`)
        const inactive = restoring && canRestoreInactive(catalog, setting)
        const { operation, handle, payload } = settingsWrite(setting, value, inactive)
        const current = settingsItems(catalog).find(item => item.handle === handle)
        if (current?.key !== setting.key || current.value !== setting.value || current.disabledReason !== setting.disabledReason ||
            (await exchange(60, catalog.writeRevision))[0] !== 1) {
          throw new SettingsChanged(`${setting.label} changed on the comma.`)
        }
        const result = await readDocument(offset => offset === 0 ? exchange(operation, handle, undefined, payload) : exchange(11, offset))
        if (result === null) throw new SettingsChanged(`${setting.label} changed on the comma.`)
        settingsCatalog = mergeSettingsState(catalog, result)
        return settingsCatalog
      }),
      getModelPage: async (slot: ModelSlot, offset: number, signal?: AbortSignal) => {
        if (!Number.isInteger(offset) || offset < 0 || offset >= 2 ** 23) throw new Error('Invalid model catalog offset.')
        return parseModelPage(await document(22, offset * 2 + modelSlotArgument(slot), signal), slot, offset)
      },
      selectModel: async (handle: number) => { await command(23, handle) },
      getModelsStatus: async (signal?: AbortSignal) => parseModelsStatus(await document(24, 0, signal)),
      refreshModelCatalog: async (slot: ModelSlot) => { await command(25, modelSlotArgument(slot)) },
      getAcceleratorDiagnostics: async (signal?: AbortSignal) => parseAcceleratorDiagnostics(await document(21, 0, signal)),
      getAcceleratorOverview: async (signal?: AbortSignal) => parseAcceleratorOverview(await document(52, 0, signal)),
      getSupportDetails: async (signal?: AbortSignal) => parseCompanionSupport(await enqueue(() =>
        readDocument(offset => offset === 0 ? exchange(53, 0, 8000) : exchange(11, offset), signal))),
      getStorage: async (clear = false, signal?: AbortSignal) => supportsStorageReport(hello) ?
        parseStorageReport(await document(55, clear ? 1 : 0, signal)) : null,
      getSoftware: async (signal?: AbortSignal) => {
        const status = await document(19, 0, signal) as SoftwareSnapshot
        const receipt = status?.request
        if (status?.revision !== 1 || !status.installed || !status.actions || !Array.isArray(status.history) ||
            (receipt != null && ((receipt.action !== 'check' && receipt.action !== 'download') ||
            !Number.isFinite(receipt.at) || receipt.at < 0 || receipt.at > 1e12 || typeof receipt.waiting !== 'boolean'))) {
          throw new Error('Unsupported software status from the comma.')
        }
        return status
      },
      requestSoftware: async (action: SoftwareAction) => {
        await command(20, action === 'check' ? 0 : 1)
      },
      getSubmodules: supportsSubmodules(hello) ?
        async (signal?: AbortSignal) => parseSubmodules(await document(74, 0, signal)) : undefined,
      /** 0 syncs every submodule; n syncs the nth in the listing. */
      syncSubmodules: supportsSubmodules(hello) ? async (index: number) => { await command(75, index) } : undefined,
      ...(supportsRepairs(hello) ? {
        repairs: {
          get: async signal => parseRepairs(await document(REPAIRS.status, 0, signal)),
          preview: async () => { await command(REPAIRS.preview, 0) },
          arm: async action => parseRepairArmed(await document(REPAIRS.arm, repairArgument(action))),
          confirm: async token => parseRepairReply(await document(REPAIRS.confirm, token)),
        } satisfies RepairsLink,
      } : {}),
      ...(supportsMaps(hello) ? {
        maps: {
          get: async (signal?: AbortSignal) => parseMapsStatus(await document(96, 0, signal)),
          select: async (country: MapRegion, state: MapRegion | null) => {
            const request = regionRequest(country, state)
            mapsReply(await enqueue(() => exchange(97, 0, undefined, request)))
          },
          request: async (action: MapsAction) => { mapsReply(await command(98, action === 'update' ? 0 : 1)) },
        },
      } : {}),
      getRoutes: (offset: number) => enqueue(() => fetchRoutes(offset)),
      refreshRoutes: supportsRouteRefresh(hello) ? (signal?: AbortSignal) => enqueue(async () => {
        signal?.throwIfAborted()
        await exchange(62, 0, 8_000)
        routeSearch = true
      }) : undefined,
      getRouteSearch: (filter: RouteFilter, offset: number, signal?: AbortSignal) => enqueue(async () => {
        signal?.throwIfAborted()
        if (routeSearch === null) await fetchRoutes(0)
        if (!routeSearch) return null
        routeMtu ??= await link.mtu().catch(() => 23)
        const available = Math.min(480, Math.floor(routeMtu) - 23)
        const chunkSize = available > 3 ? available : 0
        const plaintext = new TextEncoder().encode(JSON.stringify({ ...filter, offset }))
        const sealed = cipher.routeQuery(sequence + 1, plaintext)
        signal?.throwIfAborted()
        await write(cipher.command(++sequence, 48, sealed.length, sealed.subarray(0, chunkSize)))
        for (let position = chunkSize; position < sealed.length; position += chunkSize || 3) {
          signal?.throwIfAborted()
          const fragment = sealed.subarray(position, position + (chunkSize || 3))
          if (chunkSize > 0) await write(cipher.command(++sequence, 49, 0, fragment))
          else {
            const packed = (fragment[0] << 16) | ((fragment[1] ?? 0) << 8) | (fragment[2] ?? 0)
            await write(cipher.command(++sequence, 49, packed))
          }
        }
        const reply = cipher.decode(sequence, await read())
        signal?.throwIfAborted()
        return parseRouteSearchPage(JSON.parse(new TextDecoder().decode(reply)), offset)
      }),
      getRouteThumbnail: async (route: CatalogRoute, signal?: AbortSignal) => {
        const preview = await document(28, route.catalogIndex, signal) as { route: string; jpeg: unknown }
        if (preview.route !== route.baseName) throw new Error('The route catalog changed.')
        return thumbnailImage(preview.jpeg)
      },
      getClipThumbnail: async (route: string, clip: number, signal?: AbortSignal) => {
        if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 22) throw new Error('Invalid route clip.')
        const preview = await document(72, clip, signal) as { route: string; clip: number; jpeg: unknown }
        if (preview.route !== route || preview.clip !== clip) throw new Error('The selected recording changed.')
        return thumbnailImage(preview.jpeg)
      },
      getDeviceStatus: async (signal?: AbortSignal) => {
        const status = await document(8, 0, signal) as DeviceStatus
        if (status.revision !== 1) throw new Error('Update Companion to read this device’s diagnostics.')
        return status
      },
      getRouteOverview: async (route: CatalogRoute, signal?: AbortSignal) => {
        const overview = await document(9, route.catalogIndex, signal) as RouteOverview
        if (overview.route !== route.baseName) throw new Error('The route catalog changed. Reopen the recording.')
        return overview
      },
      setRouteRetention: async (route: CatalogRoute, keepLonger: boolean) => {
        const response = await command(keepLonger ? 50 : 51, route.catalogIndex)
        const receipt = JSON.parse(new TextDecoder().decode(response))
        if (receipt?.route !== route.baseName || receipt.keepLonger !== keepLonger) {
          throw new Error('The comma did not confirm the recording priority.')
        }
      },
      getRouteStorage: async (route: CatalogRoute, signal: AbortSignal) =>
        parseRouteStorageReview(await document(65, route.catalogIndex, signal), route.baseName),
      prepareRecordingRemoval: async (route: CatalogRoute, signal: AbortSignal) =>
        parseRecordingRemoval(await document(66, route.catalogIndex, signal), route.baseName, 'review'),
      confirmRecordingRemoval: async (route: CatalogRoute, token: number, signal: AbortSignal) => {
        if (!Number.isInteger(token) || token <= 0 || token >= 2 ** 24) throw new Error('Review the recording before removing it.')
        return parseRecordingRemoval(await document(67, token, signal), route.baseName, 'confirm')
      },
      getRouteTiming: async (route: CatalogRoute, offset: number, signal?: AbortSignal) => {
        const page = await document(33, offset, signal) as RouteTimingPage
        if (page.route !== route.baseName || !Array.isArray(page.clips) ||
            (page.pending ? page.nextOffset !== offset || page.clips.length !== 0 :
              page.nextOffset !== null && (!Number.isInteger(page.nextOffset) || page.nextOffset <= offset || page.nextOffset >= 2 ** 22))) {
          throw new Error('The recording timeline changed.')
        }
        return page
      },
      getRouteClip: async (clip: number, camera: Camera, signal?: AbortSignal) => {
        if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 22) throw new Error('Invalid route clip')
        return await document(10, (clip << 2) | CAMERAS.indexOf(camera), signal) as ClipTelemetry
      },
      getRouteLogs: async (route: string, clip: number, signal?: AbortSignal): Promise<Partial<Record<RouteLogKind, RouteLogFile>>> => {
        if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 22) throw new Error('Invalid route clip.')
        const reply = await document(64, clip, signal) as { route: string; clip: number; files: Partial<Record<RouteLogKind, unknown>> }
        if (reply?.route !== route || reply.clip !== clip || !reply.files) throw new Error('Reopen this recording to read its logs.')
        return {
          ...(reply.files.qlog !== undefined && { qlog: parseRouteLogFile('qlog', reply.files.qlog) }),
          ...(reply.files.rlog !== undefined && { rlog: parseRouteLogFile('rlog', reply.files.rlog) }),
        }
      },
      authorizeRouteLog: async (route: string, clip: number, kind: RouteLogKind, signal?: AbortSignal): Promise<ClipDownload> => {
        if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 22) throw new Error('Invalid route clip.')
        const reply = await document(63, clip * 2 + Number(kind === 'rlog'), signal) as ClipDownload & { route?: string; clip?: number }
        if (reply?.address === null) return { address: null }
        if (reply?.route !== route || reply.clip !== clip || !reply.proofKey) throw new Error('Reopen this recording to share its log.')
        return { ...reply, log: parseRouteLogFile(kind, reply.log) }
      },
      getExports: async (signal?: AbortSignal) => {
        const data = await document(43, 0, signal) as { revision: number; jobs: ExportJob[] }
        if (data?.revision !== 1 || !Array.isArray(data.jobs) || data.jobs.some(job => !job ||
            !Number.isInteger(job.id) || job.id <= 0 || job.id >= 2 ** 24 ||
            !Number.isFinite(job.created) || job.created <= 0 || job.created > 1e12 ||
            !Number.isFinite(job.duration) || job.duration < 0 ||
            (job.receipt !== undefined && (!Number.isInteger(job.receipt) || job.receipt <= 0 || job.receipt >= 2 ** 24)))) {
          throw new Error('Unsupported export queue from the comma.')
        }
        return data.jobs
      },
      queueExport: (id: number, range: DriveClipRange) => enqueue(async () => {
        const first = range.parts[0]
        const last = range.parts.at(-1)
        if (!first || !last) throw new Error('Choose a recorded range.')
        await exchange(40, id)
        await exchange(TRIM_CAMERA_COMMAND[range.camera ?? 'lq'], clipEndpoint(first, first.startFrame))
        const response = await exchange(range.onroad ? 73 : range.drivingOverlay ? 42 : 41, clipEndpoint(last, last.endFrame))
        const job = JSON.parse(new TextDecoder().decode(response)) as ExportJob & {error?: string}
        if (typeof job.error === 'string') throw new Error(job.error)
        if (job.id !== id) throw new Error('The comma did not confirm this export.')
        return job
      }),
      authorizeExport: async (id: number) => JSON.parse(new TextDecoder().decode(await command(44, id))) as ClipDownload,
      finishExport: async (id: number, saved: boolean) => { await command(saved ? 46 : 45, id) },
      acknowledgeExport: (receipt: number, signal?: AbortSignal) => enqueue(async () => {
        signal?.throwIfAborted()
        await exchange(56, receipt)
      }),
      authorizeCameraPreview: async (clip: number, camera: Exclude<Camera, 'lq'>) => {
        if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 22) throw new Error('Invalid route clip')
        const response = await command(54, (clip << 2) | CAMERAS.indexOf(camera))
        const grant = JSON.parse(new TextDecoder().decode(response)) as ClipDownload
        if (grant.address && (grant.camera !== camera || grant.render !== true)) {
          throw new Error('The comma did not authorize the selected camera.')
        }
        return grant
      },
      authorizeDownload: async (clip: number, range?: ClipRange | DriveClipRange) => enqueue(async () => {
        let response: Uint8Array
        if (range && 'parts' in range) {
          const camera = range.camera ?? 'lq'
          const first = range.parts[0]
          const last = range.parts.at(-1)
          if (!first || !last || first.number !== clip) throw new Error('Choose a recorded range.')
          try {
            await exchange(TRIM_CAMERA_COMMAND[camera], clipEndpoint(first, first.startFrame))
            response = await exchange(range.drivingOverlay ? 36 : 35, clipEndpoint(last, last.endFrame))
          } catch {
            throw new Error('The comma could not authorize this range. Refresh the drive or choose a different range.')
          }
          const grant = JSON.parse(new TextDecoder().decode(response)) as ClipDownload
          if (grant.address && ((grant.camera ?? 'lq') !== camera || JSON.stringify(grant.parts) !== JSON.stringify(range.parts.map(part =>
            [part.number, part.startFrame, part.endFrame])))) {
            throw new Error('The recording changed. Refresh the drive before saving this range.')
          }
          return grant
        } else if (range) {
          const start = Math.round(range.start * 8)
          const end = Math.round(range.end * 8)
          if (!Number.isInteger(clip) || clip < 0 || clip >= 2 ** 15 || !Number.isInteger(start) ||
              !Number.isInteger(end) || start < 0 || end > 511 || end - start < 4) {
            throw new Error('Choose a clip range of at least half a second.')
          }
          try {
            await exchange(15, (clip << 9) | start)
            response = await exchange(range.drivingOverlay ? 32 : 16, end)
          } catch {
            throw new Error(range.drivingOverlay ?
              'The comma could not authorize this driving overlay. Try another clip or choose Camera only.' :
              'Could not authorize this trim. Check the Bluetooth connection and update BluePilot if needed.')
          }
        } else {
          response = await exchange(14, clip)
        }
        return JSON.parse(new TextDecoder().decode(response)) as ClipDownload
      }),
      forget: async () => { await command(7, 0) },
      disconnect,
    })
  } catch (error) {
    await disconnect().catch(() => {})
    throw error
  }
}

export function connectCompanion(code: string, onDisconnect: () => void, signal: AbortSignal) {
  const { service, secret } = parsePairingCode(code)
  return openConnection(service, secret, false, onDisconnect, signal)
}

export const savedSecret = (saved: SavedDevice) => Uint8Array.from(saved.secret.match(/../g) ?? [], hex => Number.parseInt(hex, 16))

export function reconnectCompanion(saved: SavedDevice, onDisconnect: () => void, signal: AbortSignal) {
  return openConnection(saved.service, savedSecret(saved), true, onDisconnect, signal)
}

/** The same reconnect over the local network, to the address the comma announced there. */
export async function reconnectCompanionOverWifi(saved: SavedDevice, address: string, onDisconnect: () => void, signal: AbortSignal) {
  const { wifiTransport } = await import('./wifiSession')
  return openConnection(saved.service, savedSecret(saved), true, onDisconnect, signal, wifiTransport(address))
}
