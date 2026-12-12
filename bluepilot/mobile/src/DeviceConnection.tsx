import { useCallback, useEffect, useRef, useState } from 'react'
import { Capacitor } from '@capacitor/core'
import type { CompanionConnection, DeviceLink } from './bluetooth'
import { ConfirmAction } from './ScreenUI'
import { notePhoneEvent } from './companionSupport'
import { removeRecentDrives } from './recentDrives'
import { sessionHeld, watchSessionHolds } from './sessionHolds'
import { createSessionLink } from './sessionLink'
import type { SessionLink, SessionTransportKind } from './sessionLink'

const WIFI_FRESH_MS = 120_000
// After a Wi-Fi session to an address fails to open, that address is not tried again for this long.
const WIFI_RETRY_MS = 120_000
// How long a dropped parked session waits for the next one, while the app is in front, before the screens show the
// comma as offline. Screens keep what they show meanwhile, and their calls wait for the next session.
const RESUME_GRACE_MS = 12_000
const WIFI_KEY = 'bp.companion.wifi'

/** Whether to find and use the paired comma on this phone's Wi-Fi network: not asked yet, on, or Bluetooth only. */
export type WifiChoice = 'ask' | 'on' | 'off'

function readWifiChoice(): WifiChoice {
  try {
    const value = localStorage.getItem(WIFI_KEY)
    return value === 'on' || value === 'off' ? value : 'ask'
  } catch {
    return 'ask'
  }
}

/** A session opened while another already serves the screens, and not used. */
class Superseded extends Error {}

const hotspotBusy = (link: CompanionConnection) => link.hotspot.active || link.hotspot.connecting

/**
 * Connects to the paired comma and keeps it connected over the best link it can reach.
 *
 * A parked comma reaches the screens as one stable object (sessionLink.ts) whatever carries it. With Wi-Fi on, a comma
 * heard on this network is opened over Wi-Fi first; otherwise Bluetooth starts at once and Wi-Fi, from the comma's
 * announcement or the last address that worked, is tried alongside it. Whichever opens first serves the screens, and a
 * Bluetooth session moves to Wi-Fi as soon as the comma is heard, unless work tied to the session holds it
 * (sessionHolds.ts). A dropped session is replaced without the screens resetting, as long as one opens within the grace.
 */
export function useDevicePairing({ connection, onConnection, enabled }: {
  connection: DeviceLink | null
  onConnection: (connection: DeviceLink | null) => void
  enabled: boolean
}) {
  const native = Capacitor.isNativePlatform()
  const [status, setStatus] = useState('idle')
  const [checked, setChecked] = useState(!native)
  const [message, setMessage] = useState('')
  const [savedIdentity, setSavedIdentity] = useState<string | null>(null)
  const [kick, setKick] = useState(0)
  const [transport, setTransport] = useState<SessionTransportKind | null>(null)
  const [suspended, setSuspended] = useState(false)
  const remembered = savedIdentity !== null
  const publishTo = useRef(onConnection)
  publishTo.current = onConnection
  const session = useRef<SessionLink<CompanionConnection> | null>(null)
  const live = useRef<DeviceLink | null>(null)
  const grace = useRef<ReturnType<typeof setTimeout> | undefined>(undefined)
  const attempt = useRef<{ controller: AbortController; automatic: boolean } | null>(null)
  const wifiOpening = useRef<{ controller: AbortController; done: Promise<boolean> } | null>(null)
  const available = useRef(enabled)
  available.current = enabled
  const radio = useRef<boolean | null>(null)
  const manualDisconnect = useRef(false)
  // The paired comma's last announcement on this Wi-Fi network, if any.
  const wifi = useRef<{ address: string; seenAt: number } | null>(null)
  const wifiFailed = useRef<{ address: string; at: number } | null>(null)
  const wifiUsable = (address: string) =>
    wifiFailed.current?.address !== address || Date.now() - wifiFailed.current.at >= WIFI_RETRY_MS
  const freshWifi = () => wifi.current && Date.now() - wifi.current.seenAt < WIFI_FRESH_MS && wifiUsable(wifi.current.address) ?
    wifi.current.address : null
  // Discovery runs in the background once a comma is paired, unless the person chose Bluetooth only. It only connects
  // over Wi-Fi after they choose Use Wi-Fi. On iOS the first search shows the system's local network prompt.
  const [wifiChoice, setWifiChoiceState] = useState<WifiChoice>(readWifiChoice)
  const [wifiSeen, setWifiSeen] = useState<{ address: string; seenAt: number } | null>(null)
  const [, setTick] = useState(0)
  const [phone, setPhone] = useState({ custom: '', system: '' })
  const busy = status === 'scanning' || status === 'connecting' || status === 'disconnecting' ||
    (status === 'reconnecting' && !connection)

  /** The session or onroad link carrying calls now: null while nothing is open or a parked session is suspended. */
  const linked = useCallback((): DeviceLink | null => session.current?.current() ?? live.current, [])
  const retryLater = useCallback(() => setKick(value => value + 1), [])

  const endSession = useCallback(() => {
    clearTimeout(grace.current)
    grace.current = undefined
    const ending = session.current
    session.current = null
    ending?.close()
    setSuspended(false)
  }, [])

  const goOffline = useCallback(() => {
    endSession()
    live.current = null
    setTransport(null)
    publishTo.current(null)
  }, [endSession])

  const startGrace = useCallback(() => {
    clearTimeout(grace.current)
    grace.current = undefined
    // Timers stop with the app in the background; the grace restarts when it returns.
    if (document.visibilityState !== 'visible') return
    grace.current = setTimeout(() => {
      grace.current = undefined
      if (!session.current?.suspended()) return
      goOffline()
      if (!attempt.current && !wifiOpening.current) setStatus('idle')
    }, RESUME_GRACE_MS)
  }, [goOffline])

  /** Puts an opened link in service. Returns false when it is not wanted, and the caller closes it. */
  const install = useCallback((link: DeviceLink, explicit = false) => {
    if (link.mode === 'live') {
      endSession()
      live.current = link
    } else {
      const existing = session.current
      if (existing && !existing.closed() && existing.identity === link.identity) {
        const serving = existing.current()
        if (serving && !explicit) {
          // Never back to Bluetooth from Wi-Fi by accident (a slower attempt finishing late), and never off a session
          // whose shell, transfer or hotspot would end with it.
          if (serving.transport === 'wifi' && link.transport === 'ble') return false
          if (sessionHeld() || hotspotBusy(serving)) return false
        }
        clearTimeout(grace.current)
        grace.current = undefined
        existing.swap(link)
      } else {
        endSession()
        live.current = null
        session.current = createSessionLink(link)
      }
    }
    setSuspended(false)
    setTransport(link.transport)
    setMessage('')
    setStatus('complete')
    publishTo.current(link.mode === 'live' ? link : session.current!.link)
    return true
  }, [endSession])

  const reconnectRef = useRef<() => Promise<void>>(async () => {})

  /** A link that was in service dropped. */
  const lost = useCallback((link: DeviceLink) => {
    if (link.mode === 'live') {
      if (live.current !== link) return
      goOffline()
      if (!manualDisconnect.current) setStatus('idle')
      return
    }
    const owner = session.current
    if (!owner || owner.current() !== link) return
    if (manualDisconnect.current || !available.current) {
      goOffline()
      setStatus('idle')
      return
    }
    owner.suspend()
    setSuspended(true)
    setStatus('reconnecting')
    startGrace()
    void reconnectRef.current()
  }, [goOffline, startGrace])

  const adopt = useCallback(async (open: (lost: () => void) => Promise<DeviceLink>, signal: AbortSignal, explicit = false) => {
    let link: DeviceLink | null = null
    let dropped = false
    const candidate = await open(() => {
      dropped = true
      if (link) lost(link)
    })
    if (dropped || signal.aborted || !available.current) {
      await candidate.disconnect().catch(() => {})
      signal.throwIfAborted()
      throw new Error('The comma disconnected before the session was ready.')
    }
    if (!install(candidate, explicit)) {
      await candidate.disconnect().catch(() => {})
      throw new Superseded('Another session already serves the comma.')
    }
    link = candidate
    return candidate
  }, [install, lost])

  const markWifiFailed = useCallback((address: string) => {
    wifiFailed.current = { address, at: Date.now() }
    if (wifi.current?.address === address) {
      wifi.current = null
      setWifiSeen(null)
    }
  }, [])

  const openWifi = useCallback(async (address: string, signal: AbortSignal) => {
    const transport = await import('./bluetooth')
    const saved = await transport.savedDevice()
    signal.throwIfAborted()
    if (!saved) throw new Error('No comma is paired.')
    try {
      await adopt(lost => transport.reconnectCompanionOverWifi(saved, address, lost, signal), signal)
    } catch (error) {
      if (!signal.aborted && !(error instanceof Superseded)) markWifiFailed(address)
      throw error
    }
    const { saveWifiAddress } = await import('./wifiSession')
    saveWifiAddress(saved.service, address)
  }, [adopt, markWifiFailed])

  /**
   * Opens Wi-Fi without waiting for anything else: beside a Bluetooth search, or to move a Bluetooth session over.
   * One at a time: the comma keeps a single Wi-Fi session, and a new one closes the one before it.
   */
  const wifiAlongside = useCallback((address: string) => {
    if (wifiOpening.current || !wifiUsable(address) || manualDisconnect.current || !available.current) return
    const controller = new AbortController()
    const opening = {
      controller,
      done: openWifi(address, controller.signal).then(() => {
        // In service over Wi-Fi: a Bluetooth search still looking for the comma stops.
        if (attempt.current?.automatic) attempt.current.controller.abort()
        return true
      }, () => false).finally(() => {
        if (wifiOpening.current === opening) wifiOpening.current = null
        if (!linked()) retryLater()
      }),
    }
    wifiOpening.current = opening
  }, [linked, openWifi, retryLater])

  const reconnect = useCallback(async () => {
    if (!available.current || !native || linked() || attempt.current || manualDisconnect.current ||
        document.visibilityState !== 'visible') return
    const controller = new AbortController()
    const { signal } = controller
    attempt.current = { controller, automatic: true }
    let identity: string | undefined
    try {
      const transport = await import('./bluetooth')
      const saved = await transport.savedDevice()
      signal.throwIfAborted()
      setSavedIdentity(saved?.service ?? null)
      setChecked(true)
      if (!saved) return
      identity = saved.service
      radio.current = null
      setMessage('')
      setStatus('reconnecting')
      if (readWifiChoice() === 'on') {
        const heard = freshWifi()
        if (heard) {
          // Heard on this network just now: Wi-Fi first, Bluetooth only if it does not open.
          await openWifi(heard, signal).catch(() => signal.throwIfAborted())
        }
        if (!linked()) {
          const { lastWifiAddress } = await import('./wifiSession')
          const hint = lastWifiAddress(saved.service)
          if (hint && hint !== heard) wifiAlongside(hint)
        }
      }
      if (!linked()) {
        try {
          await adopt(lost => transport.reconnectCompanion(saved, lost, signal), signal)
        } catch (error) {
          if (error instanceof transport.BluetoothOff) radio.current = false
          throw error
        }
        radio.current = true
      }
      notePhoneEvent(identity, 'reconnect_ok')
      setStatus('complete')
    } catch {
      // Bluetooth did not open; Wi-Fi may still be opening beside it, and reports for itself.
      const opening = wifiOpening.current
      if (!linked() && opening && !signal.aborted) await opening.done
      if (linked()) {
        setStatus('complete')
        return
      }
      if (!session.current?.suspended()) setStatus('idle')
      if (!signal.aborted && available.current) {
        if (identity && radio.current !== false) notePhoneEvent(identity, 'reconnect_failed')
        if (!session.current?.suspended()) {
          setMessage(radio.current === false ? 'Turn on Bluetooth to reconnect.' :
            'The saved comma is unavailable. Check that it is powered on, then retry.')
        }
      }
    } finally {
      setChecked(true)
      attempt.current = null
      // A cancelled search (the app went to the background, or Wi-Fi took over) or a suspended session tries again.
      if (available.current && radio.current !== false && document.visibilityState === 'visible' && !linked()) {
        if (signal.aborted) retryLater()
        else if (session.current?.suspended()) setTimeout(retryLater, 1_500)
      }
    }
  }, [adopt, linked, native, openWifi, retryLater, wifiAlongside])
  reconnectRef.current = reconnect

  useEffect(() => () => {
    attempt.current?.controller.abort()
    wifiOpening.current?.controller.abort()
    const link = linked()
    endSession()
    live.current = null
    void link?.disconnect().catch(() => {})
  }, [endSession, linked])

  useEffect(() => {
    if (!enabled) {
      attempt.current?.controller.abort()
      wifiOpening.current?.controller.abort()
      return
    }
    function visibility() {
      if (document.visibilityState === 'visible') {
        if (session.current?.suspended() && !grace.current) startGrace()
        void reconnect()
      } else {
        if (attempt.current?.automatic) attempt.current.controller.abort()
        wifiOpening.current?.controller.abort()
        clearTimeout(grace.current)
        grace.current = undefined
      }
    }
    visibility()
    document.addEventListener('visibilitychange', visibility)
    return () => document.removeEventListener('visibilitychange', visibility)
  }, [connection, enabled, reconnect, kick, startGrace])

  useEffect(() => {
    if (!enabled || !native) return
    let cancelled = false
    let stop: (() => void) | undefined
    void import('./bluetooth').then(({ watchBluetoothRadio }) => {
      if (cancelled) return
      stop = watchBluetoothRadio(powered => {
        radio.current = powered
        if (powered) void reconnect()
        else {
          if (attempt.current?.automatic) attempt.current.controller.abort()
          if (!manualDisconnect.current && !linked()) setMessage('Turn on Bluetooth to reconnect.')
        }
      })
    })
    return () => { cancelled = true; stop?.() }
  }, [enabled, linked, native, reconnect])

  /** With Wi-Fi on and the comma heard: move a parked Bluetooth session over, or race Wi-Fi with a Bluetooth search. */
  const preferWifi = useCallback(() => {
    const address = freshWifi()
    if (!address || readWifiChoice() !== 'on' || manualDisconnect.current) return
    const now = linked()
    if (now?.mode === 'live' || now?.transport === 'wifi') return
    if (now && (sessionHeld() || hotspotBusy(now))) return
    if (!now && !attempt.current) {
      void reconnect()
      return
    }
    wifiAlongside(address)
  }, [linked, reconnect, wifiAlongside])

  // Same Wi-Fi network: the comma announces itself while parked. Until the person chooses, it is only noted so the app
  // can offer Wi-Fi. Discovery keeps running while connected over Wi-Fi, so a dropped session knows where to go back to.
  useEffect(() => {
    if (!enabled || !native || !remembered || wifiChoice === 'off') return
    let cancelled = false
    let stop: (() => void) | undefined
    void Promise.all([import('./bluetooth'), import('./wifiSession')]).then(async ([transport, discovery]) => {
      const saved = await transport.savedDevice()
      if (cancelled || !saved) return
      stop = discovery.watchWifiComma(transport.savedSecret(saved), address => {
        wifi.current = { address, seenAt: Date.now() }
        setWifiSeen(wifi.current)
        preferWifi()
      })
    }).catch(() => {})
    return () => { cancelled = true; stop?.() }
  }, [enabled, native, preferWifi, remembered, wifiChoice])

  // A move to Wi-Fi held for a shell, a transfer or an armed action goes ahead once nothing holds the session.
  useEffect(() => {
    if (!enabled || !native || wifiChoice !== 'on') return
    return watchSessionHolds(held => { if (!held) preferWifi() })
  }, [enabled, native, preferWifi, wifiChoice])

  // The comma shows this phone's name on its Companion panel: the one typed in the app, else the phone's own.
  useEffect(() => {
    if (!native) return
    void import('./wifiSession').then(async ({ customPhoneName, systemPhoneName }) =>
      setPhone({ custom: customPhoneName(), system: await systemPhoneName() })).catch(() => {})
  }, [native])

  useEffect(() => {
    if (connection?.mode !== 'parked' || !connection.setPhoneName) return
    const link = connection
    void import('./wifiSession').then(async ({ phoneName }) => {
      const name = await phoneName()
      if (name && session.current?.link === link) await link.setPhoneName?.(name)
    }).catch(() => {})
  }, [connection])

  async function renamePhone(name: string) {
    const { phoneName, saveCustomPhoneName } = await import('./wifiSession')
    saveCustomPhoneName(name)
    setPhone(value => ({ ...value, custom: name.trim().slice(0, 40) }))
    const link = session.current?.current()
    if (link?.setPhoneName) await link.setPhoneName(await phoneName()).catch(() => {})
  }

  // Ages "on this network" out of the connection view once announcements stop.
  const wifiHeardAt = wifiSeen?.seenAt ?? 0
  useEffect(() => {
    if (!wifiHeardAt) return
    const timer = setTimeout(() => setTick(value => value + 1), WIFI_FRESH_MS + 1_000)
    return () => clearTimeout(timer)
  }, [wifiHeardAt])

  /** Back to Bluetooth from Wi-Fi on request: the screens move with the session, or reconnect if Bluetooth fails. */
  async function moveToBluetooth(link: CompanionConnection) {
    const controller = new AbortController()
    attempt.current = { controller, automatic: false }
    try {
      const transport = await import('./bluetooth')
      const saved = await transport.savedDevice()
      if (!saved) throw new Error('No comma is paired.')
      await adopt(lost => transport.reconnectCompanion(saved, lost, controller.signal), controller.signal, true)
    } catch {
      await link.disconnect().catch(() => {})
    } finally {
      attempt.current = null
      retryLater()
    }
  }

  async function setWifiChoice(choice: WifiChoice) {
    try { localStorage.setItem(WIFI_KEY, choice) } catch { /* the choice still applies until the app closes */ }
    setWifiChoiceState(choice)
    if (choice === 'on') {
      // The comma was already heard while the app waited for this answer: use it now.
      wifiFailed.current = null
      preferWifi()
      return
    }
    wifi.current = null
    setWifiSeen(null)
    wifiOpening.current?.controller.abort()
    const link = session.current?.current()
    if (link?.transport === 'wifi' && !attempt.current) await moveToBluetooth(link)
  }

  useEffect(() => {
    if (!enabled || !remembered || (connection && !suspended)) return
    const timer = setInterval(() => void reconnect(), 30_000)
    return () => clearInterval(timer)
  }, [connection, enabled, reconnect, remembered, suspended])

  // Checks the link in use now and then and when the app returns to the front. A dead parked session is replaced.
  useEffect(() => {
    if (!enabled || !connection) return
    let pending = false
    async function verify() {
      const link = linked()
      if (!link || pending || document.visibilityState !== 'visible') return
      pending = true
      try {
        await link.ping()
      } catch {
        if (linked() === link) await link.disconnect().catch(() => {})
      } finally {
        pending = false
      }
    }
    const check = () => void verify()
    const timer = setInterval(check, 60_000)
    document.addEventListener('visibilitychange', check)
    return () => {
      clearInterval(timer)
      document.removeEventListener('visibilitychange', check)
    }
  }, [connection, enabled, linked])

  async function pair() {
    if (!available.current || !native || linked() || attempt.current) return
    const controller = new AbortController()
    const { signal } = controller
    attempt.current = { controller, automatic: false }
    manualDisconnect.current = false
    setStatus('scanning')
    setMessage('')
    try {
      const { CapacitorBarcodeScanner, CapacitorBarcodeScannerAndroidScanningLibrary, CapacitorBarcodeScannerTypeHint } =
        await import('@capacitor/barcode-scanner')
      signal.throwIfAborted()
      const scan = await CapacitorBarcodeScanner.scanBarcode({
        hint: CapacitorBarcodeScannerTypeHint.QR_CODE,
        scanInstructions: 'Scan the pairing code on your comma',
        android: { scanningLibrary: CapacitorBarcodeScannerAndroidScanningLibrary.ZXING },
      })
      signal.throwIfAborted()
      if (!scan.ScanResult) {
        setStatus('idle')
        return
      }
      setStatus('connecting')
      const { connectCompanion } = await import('./bluetooth')
      const paired = await adopt(lost => connectCompanion(scan.ScanResult, lost, signal), signal, true)
      notePhoneEvent(paired.identity, 'paired')
      if (savedIdentity && savedIdentity !== paired.identity) {
        void removeRecentDrives(savedIdentity)
        void import('./wifiSession').then(({ saveWifiAddress }) => saveWifiAddress(savedIdentity, null))
        void import('./vehicleImage').then(({ forgetVehicleImage }) => forgetVehicleImage(savedIdentity))
      }
      setSavedIdentity(paired.identity)
      setStatus('complete')
    } catch (error) {
      setStatus('idle')
      if (!signal.aborted) setMessage(error instanceof Error ? error.message : 'Connection failed. Open a new pairing code and try again.')
    } finally {
      attempt.current = null
    }
  }

  async function disconnect() {
    if (!connection || attempt.current) return
    attempt.current = { controller: new AbortController(), automatic: false }
    manualDisconnect.current = true
    wifiOpening.current?.controller.abort()
    setStatus('disconnecting')
    try {
      await connection.disconnect()
    } catch {
      setMessage('Could not confirm the disconnect.')
    } finally {
      attempt.current = null
      goOffline()
      setStatus('idle')
    }
  }

  async function forget() {
    if (!remembered || attempt.current) return
    attempt.current = { controller: new AbortController(), automatic: false }
    manualDisconnect.current = true
    wifiOpening.current?.controller.abort()
    setStatus('disconnecting')
    try {
      let revoked = false
      const open = linked()
      if (connection) {
        if (connection.mode === 'parked' && open) revoked = await connection.forget().then(() => true, () => false)
        await connection.disconnect().catch(() => {})
      }
      const [{ forgetSavedDevice }, { saveWifiAddress }] = await Promise.all([import('./bluetooth'), import('./wifiSession')])
      await forgetSavedDevice()
      if (savedIdentity) {
        void removeRecentDrives(savedIdentity)
        saveWifiAddress(savedIdentity, null)
        void import('./vehicleImage').then(({ forgetVehicleImage }) => forgetVehicleImage(savedIdentity))
      }
      setSavedIdentity(null)
      wifi.current = null
      setWifiSeen(null)
      setMessage(revoked ? '' : 'Pairing removed from this phone. Use Forget on the comma to remove its copy.')
    } catch {
      setMessage('Could not remove the saved pairing.')
    } finally {
      attempt.current = null
      goOffline()
      setStatus('idle')
    }
  }

  function reconnectNow() {
    manualDisconnect.current = false
    wifiFailed.current = null
    void reconnect()
  }

  const onWifi = Boolean(connection) && transport === 'wifi'
  // The comma as last heard on this network: while connected over Wi-Fi, the address in use.
  const found = wifiChoice !== 'off' && wifiSeen && (onWifi || Date.now() - wifiSeen.seenAt < WIFI_FRESH_MS) ? wifiSeen : null
  return {
    native, connection, checked, status, message, remembered, savedIdentity, busy, pair, disconnect, forget, reconnectNow,
    /** The transport carrying the connection now, or the last one while a dropped session is being replaced. */
    transport: connection ? transport : null,
    /** A parked session dropped and the next one is opening; the screens keep the comma meanwhile. */
    suspended: Boolean(connection) && suspended,
    wifi: { choice: wifiChoice, nearby: Boolean(found) || onWifi, found, setChoice: setWifiChoice },
    phone: { ...phone, rename: renamePhone },
  }
}

type Pairing = ReturnType<typeof useDevicePairing>

const BLUETOOTH_ICON = <svg aria-hidden="true" viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor"
  strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round"><path d="M12 2v20l6-5L6 7m0 10L18 7l-6-5" /></svg>
const WIFI_ICON = <svg aria-hidden="true" viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor"
  strokeWidth="1.8" strokeLinecap="round" strokeLinejoin="round"><path d="M2 8.5a15 15 0 0 1 20 0M5.5 12a10 10 0 0 1 13 0M9 15.5a5 5 0 0 1 6 0" /><circle cx="12" cy="19" r="1" fill="currentColor" /></svg>

/** The comma's address without its session port, as people know it from their router. */
export const wifiHost = (address: string) => address.replace(/:\d+$/, '')

/** The one-time question, asked once the paired comma is found on this phone's Wi-Fi network. */
export function WifiOffer({ pairing }: { pairing: Pairing }) {
  const { found, choice, setChoice } = pairing.wifi
  if (!pairing.remembered || choice !== 'ask' || !pairing.native || !found) return null
  return <div className="wifi-offer" role="group" aria-label="Use Wi-Fi">
    <strong>Your comma is on this <span className="nowrap">Wi-Fi</span></strong>
    <p>Use it whenever the parked comma is on this network: routes, clips and downloads are much faster. Bluetooth is
      still used on the road.</p>
    <div className="button-row">
      <button type="button" className="compact" onClick={() => void setChoice('on')}>Use Wi-Fi</button>
      <button type="button" className="secondary compact" onClick={() => void setChoice('off')}>Bluetooth only</button>
    </div>
  </div>
}

function PhoneName({ pairing }: { pairing: Pairing }) {
  const { custom, system, rename } = pairing.phone
  const [draft, setDraft] = useState(custom)
  useEffect(() => setDraft(custom), [custom])
  const generic = /^(iPhone|iPad)$/.test(system)
  function commit() {
    if (draft.trim() !== custom) void rename(draft)
  }
  return <label className="phone-name">
    <span>Name on the comma</span>
    <input type="text" value={draft} maxLength={40} placeholder={system || 'This phone'} autoComplete="off"
      enterKeyHint="done" onChange={event => setDraft(event.target.value)} onBlur={commit}
      onKeyDown={event => { if (event.key === 'Enter') event.currentTarget.blur() }} />
    {generic && !custom && <small>iOS tells apps only “{system}”. Type a name to show on the comma instead.</small>}
  </label>
}

export function ConnectionOptions({ pairing }: { pairing: Pairing }) {
  const [open, setOpen] = useState(false)
  const [confirmForget, setConfirmForget] = useState(false)
  const container = useRef<HTMLDivElement>(null)
  const trigger = useRef<HTMLButtonElement>(null)

  function close() {
    setOpen(false)
    setConfirmForget(false)
  }

  useEffect(() => {
    if (!open) return
    function outside(event: PointerEvent) {
      if (event.target instanceof Node && !container.current?.contains(event.target)) close()
    }
    function escape(event: KeyboardEvent) {
      if (event.key !== 'Escape') return
      close()
      trigger.current?.focus()
    }
    document.addEventListener('pointerdown', outside)
    document.addEventListener('keydown', escape)
    return () => {
      document.removeEventListener('pointerdown', outside)
      document.removeEventListener('keydown', escape)
    }
  }, [open])

  const { connection, status, checked, remembered, native, busy, message, wifi, suspended } = pairing
  const onWifi = pairing.transport === 'wifi' && !suspended
  const onBluetooth = pairing.transport === 'ble' && !suspended
  const live = connection?.mode === 'live'
  const label = live ? 'On road' : suspended ? 'Reconnecting' : connection ? onWifi ? 'Wi-Fi' : 'Connected' :
    status === 'reconnecting' ? 'Reconnecting' : busy || !checked ? 'Connecting' : 'Offline'
  const bluetoothState = onBluetooth ? live ? 'Connected · on the road' : 'Connected' :
    onWifi ? 'Standing by' : status === 'reconnecting' ? 'Searching…' : remembered ? 'Not connected' : 'Not paired'
  const wifiState = wifi.choice === 'off' ? 'Off' : onWifi ? 'Connected' : live ? 'Not used on the road' :
    wifi.found ? wifi.choice === 'ask' ? 'Found' : 'Comma on this network' : 'Looking on this network'
  const wifiDetail = wifi.found && !live ? wifiHost(wifi.found.address) : null
  return <div className="bluetooth-control" ref={container}>
    <button className={`connection-state bluetooth-trigger ${connection ? 'connected' : ''}`} ref={trigger} type="button"
      aria-label={`Connection options · ${label}`} aria-expanded={open} aria-controls="connection-options"
      onClick={() => open ? close() : setOpen(true)}>
      {onWifi ? WIFI_ICON : BLUETOOTH_ICON}
      <span>{label}</span>
    </button>
    {open && <div id="connection-options" className="bluetooth-popover" role="group" aria-label="Connection options">
      <strong>Connection</strong>
      <p role="status">{live ? 'Connected for Live View. Park to manage the comma.' :
        suspended ? 'Reconnecting to your comma…' :
        connection ? `Connected to the parked comma over ${onWifi ? 'Wi-Fi' : 'Bluetooth'}` :
        status === 'reconnecting' ? 'Reconnecting to your comma…' : remembered ? 'Saved comma' : 'Pair a parked comma'}</p>
      {remembered && <ul className="connection-links" aria-label="Links">
        <li className={onBluetooth ? 'active' : ''}>{BLUETOOTH_ICON}<span>Bluetooth</span><em>{bluetoothState}</em></li>
        <li className={onWifi ? 'active' : wifi.nearby ? 'ready' : ''}>{WIFI_ICON}
          <span>Wi-Fi{wifiDetail && <small>{wifiDetail}</small>}</span>
          <em>{wifiState}</em></li>
      </ul>}
      <WifiOffer pairing={pairing} />
      {remembered && native && <PhoneName pairing={pairing} />}
      {remembered && native && (wifi.choice !== 'ask' || !wifi.found) && <label className="wifi-toggle">
        <input type="checkbox" checked={wifi.choice === 'on'} disabled={busy}
          onChange={event => void wifi.setChoice(event.target.checked ? 'on' : 'off')} />
        <span>Use Wi-Fi when the comma is on this network</span>
      </label>}
      {confirmForget ? <ConfirmAction title="Forget this pairing?" action="Forget pairing" busy={busy}
        description="You’ll need a new QR code to connect this phone again."
        onCancel={() => setConfirmForget(false)} onConfirm={() => void pairing.forget().then(() => setConfirmForget(false))} /> :
        <div className="bluetooth-actions">
          {connection ? <button type="button" className="secondary compact" disabled={busy}
            onClick={() => void pairing.disconnect()}>Disconnect</button> : <>
            {remembered && <button type="button" className="compact" disabled={busy} onClick={pairing.reconnectNow}>Reconnect</button>}
            <button type="button" className="secondary compact" disabled={!native || busy || !checked} onClick={() => void pairing.pair()}>
              {remembered ? 'Scan a new QR code' : 'Scan pairing QR'}
            </button>
          </>}
          {remembered && <button type="button" className="secondary compact danger" disabled={busy}
            onClick={() => setConfirmForget(true)}>Forget pairing</button>}
        </div>}
      {message && <p className="error" role="alert">{message}</p>}
      {!native && <p>Open the installed app to pair and connect.</p>}
    </div>}
  </div>
}
