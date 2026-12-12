import { createContext, useContext, useEffect, useRef, useState } from 'react'
import type { ReactNode } from 'react'
import type { CompanionConnection, LiveConnection } from './bluetooth'
import type { SettingsSection } from './navigation'
import { allowsSettingValue, customColorArgument, formatSettingValue, numberSteps, numberValue, parseTextValue, searchSettings, sectionItems, settingsItems,
  SettingRefused, SettingsChanged, subPanelOpen } from './deviceSettings'
import type { CatalogSection, DeviceSetting, DrivingSetting, DrivingSettings, SettingMatch, SettingsCatalog, SettingsPanel, SettingValue,
  SubPanel } from './deviceSettings'
import { ConfirmAction, ScreenBack, ScreenMessage, Segments } from './ScreenUI'
import { useBottomSheet } from './useBottomSheet'

import { MAX_DISPLAY_BACKUP_BYTES, MAX_SAVED_BACKUPS, parseBackupLibrary, parseDisplayBackup, restoreReviewMatches, restoreSettings, reviewDisplayBackup,
  serializeBackupLibrary, serializeDisplayBackup, snapshotSettings } from './displayBackup'
import type { BackupLibrary, DisplayBackup } from './displayBackup'
import { shareTextFile } from './shareTextFile'
import './styles/settings.css'

const BACKUP_KEY = 'companion-settings-backups-v1'
const OLD_BACKUP_KEY = 'companion-display-backup-v1'
const recoveryKey = (device: string | null) => `recovery/${device ?? ''}`
export type SettingsLocation = { panel: string | null; sub: string | null }

function availableBackups(demo: boolean): BackupLibrary {
  try {
    const storage = demo ? sessionStorage : localStorage
    const current = storage.getItem(BACKUP_KEY)
    if (current) return parseBackupLibrary(current)
    const previous = storage.getItem(OLD_BACKUP_KEY)
    if (previous) return { saved: [{ id: 'previous', backup: parseDisplayBackup(previous, true) }], recoveries: [] }
  } catch {
    // A damaged file should not prevent opening device settings.
  }
  return { saved: [], recoveries: [] }
}

const backupDate = (backup: DisplayBackup) => new Date(backup.created).toLocaleString(undefined, { dateStyle: 'medium', timeStyle: 'short' })

function BackupReview({ backup, settings }: { backup: DisplayBackup; settings: SettingsCatalog | null }) {
  if (!settings) return <p>Connect over Bluetooth to check the backup against your comma’s device settings.</p>
  const { items, missing } = reviewDisplayBackup(backup, settings)
  const changes = items.filter(item => item.state === 'change' || item.state === 'inactive')
  const dependent = items.filter(item => item.state === 'dependent')
  const same = items.filter(item => item.state === 'same')
  const unavailable = items.filter(item => item.state === 'incompatible')
  const driving = [...changes, ...dependent].filter(item => item.driving).length

  return <div className="backup-review">
    <dl className="metadata-grid">
      <div><dt>Ready to change</dt><dd>{changes.length}</dd></div>
      <div><dt>Already set</dt><dd>{same.length}</dd></div>
      <div><dt>Check on restore</dt><dd>{dependent.length}</dd></div>
      <div><dt>Unavailable</dt><dd>{unavailable.length + missing}</dd></div>
    </dl>
    {driving > 0 && <p className="setting-driving-note">
      {driving} {driving === 1 ? 'change affects' : 'changes affect'} how the car drives. Check them before you restore.
    </p>}
    {(changes.length > 0 || dependent.length > 0) && <details open>
      <summary>Review changes</summary>
      <ul className="backup-changes">{[...changes, ...dependent].map(item => <li key={item.key}>
        <strong>{item.label}{item.driving && <span className="setting-badge driving">Driving</span>}</strong>
        <span>{item.before} → {item.after}</span>
        {item.state === 'inactive' ? <small>Restores the saved value for when this control is enabled.</small> :
          item.reason && <small>{item.reason} Availability is checked again during restore.</small>}
      </li>)}</ul>
    </details>}
    {(unavailable.length > 0 || missing > 0) && <details>
      <summary>Unavailable settings</summary>
      <ul className="backup-changes">{unavailable.map(item => <li key={item.key}>
        <strong>{item.label}</strong><small>{item.reason ?? 'The saved value is unavailable on this comma.'}</small>
      </li>)}
      {missing > 0 && <li><small>{missing} settings aren’t present on this comma.</small></li>}</ul>
    </details>}
  </div>
}

// sunnylink's panel icons, drawn as simple line art; an unknown name gets the generic gear.
const ICONS: Record<string, string> = {
  steering_wheel: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18Zm0 7a2 2 0 1 0 0 4 2 2 0 0 0 0-4Zm-8.5 1.5 6.5 1M20.5 11.5l-6.5 1M12 14v6.5',
  cruise_control: 'M4.5 16a7.5 7.5 0 1 1 15 0M12 16l4-5M7 16h.01M17 16h.01M12 8.5v.01',
  display: 'M3.5 5h17v11h-17zM9 20h6M12 16v4',
  visuals: 'M2.5 12s3.5-6.5 9.5-6.5 9.5 6.5 9.5 6.5-3.5 6.5-9.5 6.5S2.5 12 2.5 12Zm9.5-3a3 3 0 1 0 0 6 3 3 0 0 0 0-6Z',
  toggles: 'M7 6h10a4 4 0 0 1 0 8H7a4 4 0 0 1 0-8Zm10 2.2a1.8 1.8 0 1 0 0 3.6M4 19h16',
  device: 'M7 3.5h10v17H7zM11 17.5h2',
  software: 'M12 3.5v11m0 0 4-4m-4 4-4-4M4.5 15v4.5h15V15',
  developer: 'M8.5 7 3.5 12l5 5M15.5 7l5 5-5 5M13.5 4.5l-3 15',
  models: 'M12 3.5 20 8v8l-8 4.5L4 16V8zM4 8l8 4.5L20 8M12 12.5v8',
  vehicle: 'M4 15.5V12l2-5h12l2 5v3.5zM4 15.5V18h3v-2.5M17 15.5V18h3v-2.5M6.5 12h11M7.5 14h.01M16.5 14h.01',
  more: 'M4 7h9M17 7h3M4 17h3M11 17h9M15 5v4M9 15v4',
}
const GEAR = 'M12 8.5a3.5 3.5 0 1 0 0 7 3.5 3.5 0 0 0 0-7ZM12 2.5v3M12 18.5v3M2.5 12h3M18.5 12h3M5.3 5.3l2.1 2.1M16.6 16.6l2.1 2.1M5.3 18.7l2.1-2.1M16.6 7.4l2.1-2.1'

function PanelIcon({ name }: { name: string }) {
  return <svg className="settings-icon" viewBox="0 0 24 24" aria-hidden="true" focusable="false">
    <path d={ICONS[name] ?? GEAR} />
  </svg>
}

function Badges({ item }: { item: DeviceSetting }) {
  if (!item.driving && !item.restart && !item.readOnly) return null
  return <span className="setting-badges">
    {item.driving && <span className="setting-badge driving" title="Changes how the car is controlled">Affects driving</span>}
    {item.restart && <span className="setting-badge restart">Applies next drive</span>}
    {item.readOnly && <span className="setting-badge">Read only</span>}
  </span>
}

const compactButtons = (item: Extract<DeviceSetting, { kind: 'buttons' | 'choice' }>) =>
  item.kind === 'buttons' && item.options.length <= 4 && item.options.reduce((total, option) => total + option.label.length, 0) <= 36

function NumberControl({ item, disabled, describedBy, onChange }: {
  item: Extract<DeviceSetting, { kind: 'number' }>; disabled: boolean; describedBy: string; onChange: (value: SettingValue) => void
}) {
  const [draft, setDraft] = useState(item.value)
  useEffect(() => setDraft(item.value), [item.value])
  const last = Math.round((item.max - item.min) / item.step)
  const position = numberSteps(item, draft) ?? Math.min(last, Math.max(0, Math.round((draft - item.min) / item.step)))
  const move = (steps: number) => setDraft(numberValue(item, Math.min(last, Math.max(0, steps))))
  return <div className="setting-range">
    <button type="button" className="secondary compact" aria-label={`Decrease ${item.label}`} disabled={disabled || position <= 0}
            onClick={() => move(position - 1)}>−</button>
    <input type="range" min={0} max={last} step={1} value={position} disabled={disabled} aria-label={item.label}
           aria-describedby={describedBy} aria-valuetext={formatSettingValue(item, draft)}
           onChange={event => move(Number(event.target.value))} />
    <button type="button" className="secondary compact" aria-label={`Increase ${item.label}`} disabled={disabled || position >= last}
            onClick={() => move(position + 1)}>+</button>
    <output className="setting-number-value">{formatSettingValue(item, draft)}</output>
    {draft !== item.value && <div className="setting-number-apply">
      <button type="button" className="text-button" disabled={disabled} onClick={() => setDraft(item.value)}>Reset</button>
      <button type="button" className="compact" disabled={disabled} onClick={() => onChange(draft)}>Apply</button>
    </div>}
  </div>
}

const TEXT_HINTS = { int: 'Enter a whole number.', float: 'Enter a number.', string: 'Use up to 400 bytes of printable text.', json: '' }

function TextControl({ item, disabled, id, describedBy, onChange }: {
  item: Extract<DeviceSetting, { kind: 'text' }>; disabled: boolean; id: string; describedBy: string; onChange: (value: SettingValue) => void
}) {
  const shown = String(item.value)
  const [draft, setDraft] = useState(shown)
  if (item.format === 'json') return <code className="setting-json" aria-labelledby={`${id}-label`}>{shown || 'Not set'}</code>
  const value = parseTextValue(item, draft)
  const changed = draft !== shown
  return <form className="setting-entry" onSubmit={event => {
    event.preventDefault()
    if (changed && value !== undefined) onChange(value)
  }}>
    <input type="text" value={draft} disabled={disabled} aria-labelledby={`${id}-label`} aria-describedby={describedBy || undefined}
           aria-invalid={changed && value === undefined} inputMode={item.format === 'float' ? 'decimal' : 'text'}
           spellCheck={false} autoCapitalize="off" autoComplete="off" placeholder={item.format === 'string' ? 'Not set' : undefined}
           onChange={event => setDraft(event.target.value)} />
    {changed && <div className="setting-number-apply">
      {value === undefined && <small className="setting-reason">{TEXT_HINTS[item.format]}</small>}
      <button type="button" className="text-button" onClick={() => setDraft(shown)}>Reset</button>
      <button type="submit" className="compact" disabled={disabled || value === undefined}>Apply</button>
    </div>}
  </form>
}

function SettingControl({ item, saving, onChange, path }: {
  item: DeviceSetting; saving: boolean; onChange: (value: SettingValue) => void; path?: string
}) {
  const disabled = saving || item.disabledReason !== null || item.readOnly === true
  const id = `setting-${item.handle}`
  const describedBy = [item.description && `${id}-description`, item.disabledReason && `${id}-reason`].filter(Boolean).join(' ')
  const text = <span className="setting-text">
    {path && <small className="setting-path">{path}</small>}
    <strong id={`${id}-label`}>{item.label}</strong>
    <Badges item={item} />
    {item.description && <small id={`${id}-description`}>{item.description}</small>}
    {item.disabledReason && <small className="setting-reason" id={`${id}-reason`}>{item.disabledReason}</small>}
    {item.details && <details className="setting-details"><summary>More</summary><p>{item.details}</p></details>}
  </span>
  const className = `setting-row kind-${item.kind}${item.parent !== undefined ? ' setting-child' : ''}${item.disabledReason ? ' is-disabled' : ''}`

  if (item.kind === 'toggle') {
    return <label className={className}>
      {text}
      <input type="checkbox" role="switch" aria-label={item.label} aria-describedby={describedBy || undefined}
             checked={item.value} disabled={disabled} onChange={event => onChange(event.target.checked)} />
    </label>
  }
  if (item.kind === 'number') {
    return <div className={className} role="group" aria-labelledby={`${id}-label`}>
      {text}
      <NumberControl item={item} disabled={disabled} describedBy={describedBy} onChange={onChange} />
    </div>
  }
  if (item.kind === 'text') {
    return <div className={className} role="group" aria-labelledby={`${id}-label`}>
      {text}
      <TextControl key={String(item.value)} item={item} disabled={disabled} id={id} describedBy={describedBy} onChange={onChange} />
    </div>
  }
  const known = item.options.some(option => option.value === item.value)
  return <div className={className} role="group" aria-labelledby={`${id}-label`}>
    {text}
    {compactButtons(item) ?
      <div className="setting-options" role="radiogroup" aria-labelledby={`${id}-label`} aria-describedby={describedBy || undefined}>
        {item.options.map(option => <button key={option.wire} type="button" role="radio" aria-checked={option.value === item.value}
          className="compact" title={option.disabledReason} disabled={disabled || Boolean(option.disabledReason)}
          onClick={() => option.value !== item.value && onChange(option.value)}>{option.label}</button>)}
      </div> :
      <select aria-labelledby={`${id}-label`} aria-describedby={describedBy || undefined} value={JSON.stringify(item.value)} disabled={disabled}
              onChange={event => onChange(JSON.parse(event.target.value) as SettingValue)}>
        {!known && <option disabled value={JSON.stringify(item.value)}>Current: {formatSettingValue(item, item.value)}</option>}
        {item.options.map(option => <option key={option.wire} value={JSON.stringify(option.value)} disabled={Boolean(option.disabledReason)}>
          {option.label}{option.disabledReason ? ` (${option.disabledReason})` : ''}
        </option>)}
      </select>}
    {item.customColor !== undefined && <CustomPathColor key={String(item.value)} item={item} disabled={disabled} onChange={onChange} />}
  </div>
}

function CustomPathColor({ item, disabled, onChange }: {
  item: Extract<DeviceSetting, { kind: 'buttons' | 'choice' }>; disabled: boolean; onChange: (value: SettingValue) => void
}) {
  const [color, setColor] = useState(typeof item.value === 'string' && item.value.startsWith('#') ? item.value : '#48BEF1')
  const valid = customColorArgument(item, color) !== undefined
  return <div className="custom-path-color">
    <label>Custom color
      <input type="color" value={color.toLowerCase()} disabled={disabled}
             onChange={event => setColor(event.target.value.toUpperCase())} />
    </label>
    <button type="button" className="secondary compact" disabled={disabled || !valid || item.value === color}
            onClick={() => onChange(color)}>Apply color</button>
    {!valid && <small>Choose a brighter color so the path stays visible.</small>}
  </div>
}

// A confirmation that belongs under one setting (a test maneuver's attestation), shown beside it.
const Inline = createContext<(item: DeviceSetting) => ReactNode>(() => null)

function SettingsList({ items, saving, onChange }: { items: DeviceSetting[]; saving: boolean; onChange: (item: DeviceSetting, value: SettingValue) => void }) {
  const inline = useContext(Inline)
  return <div className="settings-list">
    {items.map(item => <div key={item.handle} className="setting-slot">
      <SettingControl item={item} saving={saving} onChange={value => onChange(item, value)} />
      {inline(item)}
    </div>)}
  </div>
}

/** The settings the comma applies while the car drives, over the live link. Others show grayed until the car parks. */
function DrivingSettingsView({ link, active }: { link: LiveConnection; active: boolean }) {
  const [loaded, setLoaded] = useState<{ link: LiveConnection; settings: DrivingSettings } | null>(null)
  const settings = loaded?.link === link ? loaded.settings : null
  const setSettings = (next: DrivingSettings) => setLoaded({ link, settings: next })
  const fetched = useRef<{ link: LiveConnection; retry: number } | null>(null)
  const [retry, setRetry] = useState(0)
  const [saving, setSaving] = useState(false)
  const [confirm, setConfirm] = useState<{ item: DrivingSetting; value: SettingValue } | null>(null)
  const [filter, setFilter] = useState('')
  const [error, setError] = useState('')
  const [message, setMessage] = useState('')

  // Read over Bluetooth once the Settings tab is open, and again on Refresh or a new link: it holds the live view's link
  // for a few seconds.
  useEffect(() => {
    if (!active || (fetched.current?.link === link && fetched.current.retry === retry)) return
    const request = new AbortController()
    let done = false
    fetched.current = { link, retry }
    setError('')
    link.getDrivingSettings(request.signal).then(result => {
      done = true
      if (!request.signal.aborted) setLoaded({ link, settings: result })
    }).catch(() => {
      done = true
      if (!request.signal.aborted) setError('Could not load the settings from the comma. Update BluePilot on the comma or reconnect.')
    })
    return () => {
      request.abort()
      if (!done) fetched.current = null
    }
  }, [active, link, retry])

  async function apply(item: DrivingSetting, value: SettingValue, confirmed = false) {
    if (!settings || saving) return
    setConfirm(null)
    setSaving(true)
    setError('')
    setMessage('')
    try {
      const updated = await link.setDrivingSetting(settings, item, value, confirmed)
      setSettings(updated)
      if (updated.items.find(entry => entry.handle === item.handle)?.value !== value) throw new Error('Write was not confirmed.')
      setMessage(`${item.label} changed.`)
    } catch (cause) {
      setError(cause instanceof SettingRefused ? cause.message : `The comma did not confirm the change to ${item.label.toLowerCase()}.`)
      if (!(cause instanceof SettingRefused)) setRetry(value => value + 1)
    } finally {
      setSaving(false)
    }
  }

  function request(item: DeviceSetting, value: SettingValue) {
    const setting = item as DrivingSetting
    if (setting.confirm) setConfirm({ item: setting, value })
    else void apply(setting, value)
  }

  const words = filter.trim().toLowerCase().split(/\s+/).filter(Boolean)
  const matches = (label: string, group: string) => words.every(word => `${group} ${label}`.toLowerCase().includes(word))
  const groups = new Map<string, { items: DrivingSetting[]; parked: DrivingSettings['parked'] }>()
  for (const item of settings?.items ?? []) {
    if (matches(item.label, item.group)) (groups.get(item.group) ?? groups.set(item.group, { items: [], parked: [] }).get(item.group)!).items.push(item)
  }
  for (const item of settings?.parked ?? []) {
    if (matches(item.label, item.group)) (groups.get(item.group) ?? groups.set(item.group, { items: [], parked: [] }).get(item.group)!).parked.push(item)
  }
  return <>
    {confirm && <DrivingConfirmSheet item={confirm.item} value={confirm.value} onCancel={() => setConfirm(null)}
                                     onConfirm={() => void apply(confirm.item, confirm.value, true)} />}
    <div className="section-heading">
      <h2>Settings while driving</h2>
      {settings && <button className="text-button" type="button" disabled={saving} onClick={() => setRetry(value => value + 1)}>Refresh</button>}
    </div>
    <p>The comma applies these right away. Let a passenger change them, or wait until you are stopped. Grayed settings change
      when the comma is parked.</p>
    {!settings && !error && <p role="status">Loading settings from the comma…</p>}
    {settings && <>
      <label className="field settings-search">Find a setting
        <input type="search" value={filter} onChange={event => setFilter(event.target.value)} placeholder="Search settings" />
      </label>
      {[...groups].map(([group, entries]) => <section key={group} className="settings-section" aria-label={group}>
        <h3>{group}</h3>
        <SettingsList items={entries.items} saving={saving} onChange={request} />
        {entries.parked.length > 0 && <div className="settings-list">
          {entries.parked.map(item => <div key={item.handle} className="setting-row is-disabled">
            <span className="setting-text"><strong>{item.label}</strong><small className="setting-reason">Park to change</small></span>
          </div>)}
        </div>}
      </section>)}
      {!groups.size && <p className="settings-empty">No settings match.</p>}
    </>}
    {error && <div className="inline-feedback error" role="alert">{error}
      {!settings && <button className="text-button" type="button" onClick={() => setRetry(value => value + 1)}>Reload settings</button>}
    </div>}
    {message && <div className="inline-feedback" role="status">{message}</div>}
  </>
}

const CONFIRM_ARM_MS = 1500

/** Asks before a setting that changes how the car drives is changed on the road. Confirm unlocks after a moment, so a
 * stray second tap cannot pass it. */
function DrivingConfirmSheet({ item, value, onCancel, onConfirm }: {
  item: DrivingSetting; value: SettingValue; onCancel: () => void; onConfirm: () => void
}) {
  const { panel, layer, dismiss } = useBottomSheet(onCancel)
  const cancel = useRef<HTMLButtonElement>(null)
  const [armed, setArmed] = useState(false)
  useEffect(() => {
    cancel.current?.focus()
    const timer = window.setTimeout(() => setArmed(true), CONFIRM_ARM_MS)
    const escape = (event: KeyboardEvent) => { if (event.key === 'Escape') dismiss() }
    document.addEventListener('keydown', escape)
    return () => {
      window.clearTimeout(timer)
      document.removeEventListener('keydown', escape)
    }
  }, [dismiss])
  return <div className="gx-sheet-layer" ref={layer} onClick={event => { if (event.target === event.currentTarget) dismiss() }}>
    <div className="gx-sheet driving-confirm" role="alertdialog" aria-modal="true" aria-labelledby="driving-confirm-title"
         aria-describedby="driving-confirm-warning" tabIndex={-1} ref={panel}>
      <div className="grab" aria-hidden="true" />
      <h2 id="driving-confirm-title">Change {item.label} while driving?</h2>
      <p className="driving-confirm-group">{item.group}</p>
      <dl className="driving-confirm-values">
        <div><dt>Now</dt><dd>{formatSettingValue(item, item.value)}</dd></div>
        <div><dt>New</dt><dd>{formatSettingValue(item, value)}</dd></div>
      </dl>
      <p id="driving-confirm-warning" className="driving-confirm-warning">The car is moving. This changes how it drives,
        and the comma uses the new value right away.</p>
      <div className="button-row">
        <button ref={cancel} className="secondary" type="button" onClick={() => dismiss()}>Cancel</button>
        <button className="driving-confirm-go" type="button" disabled={!armed} onClick={onConfirm}>
          {armed ? 'Confirm change' : 'Confirm change…'}</button>
      </div>
    </div>
  </div>
}

function SubPanelRow({ settings, sub, onOpen }: { settings: SettingsCatalog; sub: SubPanel; onOpen: () => void }) {
  const open = subPanelOpen(settings, sub)
  const driving = sub.items.some(item => item.driving)
  return <button type="button" className="settings-sub-row secondary" onClick={onOpen}>
    <span>
      <strong>{sub.label}</strong>
      <small>{sub.items.length} {sub.items.length === 1 ? 'setting' : 'settings'}{driving ? ' · affects driving' : ''}</small>
      {!open && sub.reason && <small className="setting-reason">{sub.reason}</small>}
    </span>
    <span className="chevron" aria-hidden="true">›</span>
  </button>
}

function SectionView({ settings, section, saving, onChange, onSub }: {
  settings: SettingsCatalog; section: CatalogSection; saving: boolean
  onChange: (item: DeviceSetting, value: SettingValue) => void; onSub: (sub: SubPanel) => void
}) {
  return <section className="settings-section" aria-label={section.title}>
    <h3>{section.title}</h3>
    {section.description && <p className="settings-section-description">{section.description}</p>}
    <SettingsList items={section.items} saving={saving} onChange={onChange} />
    {section.subPanels.map(sub => <SubPanelRow key={sub.id} settings={settings} sub={sub} onOpen={() => onSub(sub)} />)}
  </section>
}

function SearchResults({ matches, saving, onChange, onOpen }: {
  matches: SettingMatch[]; saving: boolean; onChange: (item: DeviceSetting, value: SettingValue) => void
  onOpen: (panel: SettingsPanel, sub?: SubPanel) => void
}) {
  const inline = useContext(Inline)
  if (!matches.length) return <p className="settings-empty">No device settings match this search.</p>
  const panels = [...new Set(matches.map(match => match.panel))]
  return <div className="settings-results" aria-live="polite">
    <p className="settings-result-count">{matches.length} {matches.length === 1 ? 'setting' : 'settings'}</p>
    {panels.map(panel => <section key={panel.id} className="settings-section" aria-label={panel.label}>
      <div className="settings-result-head">
        <h3><PanelIcon name={panel.icon} />{panel.label}</h3>
        <button type="button" className="text-button" onClick={() => onOpen(panel)}>Open <span aria-hidden="true">›</span></button>
      </div>
      <div className="settings-list">
        {matches.filter(match => match.panel === panel).map(({ section, sub, item }) => <div key={item.handle} className="setting-slot">
          <SettingControl item={item} saving={saving} onChange={value => onChange(item, value)}
                          path={[section.title, sub?.label].filter(Boolean).join(' › ')} />
          {inline(item)}
        </div>)}
      </div>
    </section>)}
  </div>
}

function CategoryHome({ settings, onOpen }: { settings: SettingsCatalog; onOpen: (panel: SettingsPanel) => void }) {
  return <div className="settings-panels">
    {settings.panels.map(panel => {
      const items = panel.sections.flatMap(sectionItems)
      const disabled = items.filter(item => item.disabledReason !== null).length
      const driving = items.some(item => item.driving)
      return <button key={panel.id} type="button" className="settings-panel-card" onClick={() => onOpen(panel)}>
        <PanelIcon name={panel.icon} />
        <span className="settings-panel-text">
          <strong>{panel.label}</strong>
          {panel.description && <small>{panel.description}</small>}
          <span className="settings-panel-meta">
            <span>{panel.count} {panel.count === 1 ? 'setting' : 'settings'}</span>
            {disabled > 0 && <span>{disabled} unavailable now</span>}
            {driving && <span className="setting-badge driving">Driving</span>}
          </span>
        </span>
        <span className="chevron" aria-hidden="true">›</span>
      </button>
    })}
  </div>
}

export function SettingsScreen({ connection, liveLink, deviceIdentity, demo, active, onDemo, view, onViewChange, location, onLocation }: {
  connection: CompanionConnection | null; liveLink: LiveConnection | null; deviceIdentity: string | null; demo: boolean; active: boolean
  onDemo: () => void
  view: SettingsSection; onViewChange: (view: SettingsSection) => void
  location: SettingsLocation; onLocation: (location: SettingsLocation, parent: boolean) => void
}) {
  const [loaded, setLoaded] = useState<{ source: CompanionConnection; catalog: SettingsCatalog } | null>(null)
  const settings = loaded?.source === connection ? loaded.catalog : null
  const live = useRef(connection)
  live.current = connection
  const [saving, setSaving] = useState(false)
  const [attesting, setAttesting] = useState<{ item: DeviceSetting; value: SettingValue } | null>(null)
  const [message, setMessage] = useState('')
  const [error, setError] = useState('')
  const [filter, setFilter] = useState('')
  const [library, setLibrary] = useState(() => availableBackups(demo))
  const [selection, setSelection] = useState('')
  const saved = library.saved.find(entry => entry.id === selection) ?? library.saved[0]
  const currentRecovery = deviceIdentity === null ? undefined : library.recoveries.find(entry => entry.device === deviceIdentity)
  const recovery = library.recoveries.find(entry => recoveryKey(entry.device) === selection) ??
    (saved ? undefined : currentRecovery ?? library.recoveries[0])
  const backup = recovery?.backup ?? saved?.backup
  const pending = currentRecovery?.target
  const reviewingPending = Boolean(pending && (recovery ? recovery === currentRecovery : pending === saved?.id))
  const canRestore = Boolean(connection && (!recovery || recovery.device === connection.identity) && (!pending || reviewingPending))
  const savedInUse = saved !== undefined && library.recoveries.some(entry => entry.target === saved.id)
  const mayRemove = recovery ? !recovery.target || recovery !== currentRecovery : Boolean(saved && !savedInUse)
  const [imported, setImported] = useState<DisplayBackup | null>(null)
  const [fileBusy, setFileBusy] = useState(false)
  const filePicker = useRef<HTMLInputElement>(null)
  const [confirming, setConfirming] = useState(false)
  const reviewHasChanges = Boolean(confirming && backup && settings && reviewDisplayBackup(backup, settings).items.some(
    item => item.state !== 'same' && item.state !== 'incompatible'))
  const [removing, setRemoving] = useState(false)
  const [restoreProgress, setRestoreProgress] = useState<number | null>(null)
  const [retry, setRetry] = useState(0)
  const lastRefresh = useRef(0)

  useEffect(() => {
    if (!active) return
    setLoaded(previous => previous?.source === connection ? previous : null)
    setConfirming(false)
    setRemoving(false)
    setError('')
    setMessage('')
    if (!connection) return
    const request = new AbortController()
    const refreshCatalog = lastRefresh.current !== retry
    lastRefresh.current = retry
    connection.getSettings(request.signal, refreshCatalog).then(result => {
      if (!request.signal.aborted) setLoaded({ source: connection, catalog: result })
    }).catch(() => {
      if (!request.signal.aborted) setError('Could not load the device settings. Reconnect or update BluePilot on the comma.')
    })
    return () => request.abort()
  }, [active, connection, retry])

  useEffect(() => {
    setConfirming(false)
    setRemoving(false)
    setImported(null)
    setAttesting(null)
    setMessage('')
    if (settings) setError('')
  }, [view, location.panel, location.sub])

  function request(item: DeviceSetting, value: SettingValue) {
    if (!connection || saving || fileBusy || !allowsSettingValue(item, value)) return
    if (item.attestation) setAttesting({ item, value })
    else void change(item, value)
  }

  async function change(item: DeviceSetting, value: SettingValue) {
    setAttesting(null)
    if (!connection || saving || fileBusy || !allowsSettingValue(item, value)) return
    setSaving(true)
    setMessage('')
    setError('')
    try {
      const catalog = await connection.setSetting(item, value)
      if (live.current !== connection) return
      setLoaded({ source: connection, catalog })
      if (settingsItems(catalog).find(control => control.key === item.key)?.value !== value) {
        throw new Error('Write was not confirmed.')
      }
      setMessage(`${item.label} saved.`)
    } catch (cause) {
      if (live.current !== connection) return
      setError(cause instanceof SettingsChanged ? `${cause.message} Check the current value before editing it again.` :
        `The comma did not confirm the change to ${item.label.toLowerCase()}.`)
      const updated = await connection.getSettings().catch(() => null)
      if (live.current === connection) setLoaded(updated ? { source: connection, catalog: updated } : null)
    } finally {
      setSaving(false)
    }
  }

  function storeLibrary(next: BackupLibrary) {
    const storage = demo ? sessionStorage : localStorage
    storage.setItem(BACKUP_KEY, serializeBackupLibrary(next))
    setLibrary(next)
  }

  function saveBackup(value: DisplayBackup, feedback: string) {
    setError('')
    setMessage('')
    try {
      if (library.saved.length >= MAX_SAVED_BACKUPS) throw new Error('Delete a saved backup to make room for another.')
      const id = crypto.randomUUID()
      storeLibrary({ ...library, saved: [{ id, backup: value }, ...library.saved] })
      setSelection(id)
      setImported(null)
      setMessage(feedback)
    } catch (cause) {
      setError(library.saved.length >= MAX_SAVED_BACKUPS && cause instanceof Error ? cause.message : 'Could not save the backup on this phone.')
    }
  }

  async function createBackup() {
    if (!connection || !settings || saving || fileBusy) return
    setFileBusy(true)
    setError('')
    setMessage('')
    try {
      const latest = await connection.getSettings(undefined, true)
      if (live.current !== connection) throw new Error('The active comma changed.')
      setLoaded({ source: connection, catalog: latest })
      const values = snapshotSettings(latest)
      if (!Object.keys(values).length) throw new Error('The comma has no restorable preferences.')
      saveBackup({ created: new Date().toISOString(), values }, 'Settings backup saved on this phone.')
    } catch {
      setError('Could not read the comma’s current settings.')
    } finally {
      setFileBusy(false)
    }
  }

  async function openRestoreReview(target?: string) {
    if (!connection || saving || fileBusy || (target === undefined && (!backup || !canRestore))) return
    setFileBusy(true)
    setError('')
    setMessage('')
    try {
      const latest = await connection.getSettings(undefined, true)
      if (live.current !== connection) return
      setLoaded({ source: connection, catalog: latest })
      if (target !== undefined) setSelection(target)
      setConfirming(true)
    } catch {
      setError('Could not check the backup against the current device settings.')
    } finally {
      setFileBusy(false)
    }
  }

  async function importBackup(file: File) {
    setFileBusy(true)
    setImported(null)
    setError('')
    setMessage('')
    try {
      if (file.size > MAX_DISPLAY_BACKUP_BYTES) throw new Error('Settings backup files must be 32 KB or smaller.')
      setImported(parseDisplayBackup(await file.text()))
    } catch (error) {
      setError(error instanceof SyntaxError ? 'Could not read this settings backup as JSON.' :
        error instanceof Error ? error.message : 'Could not open this settings backup.')
    } finally {
      setFileBusy(false)
    }
  }

  async function exportBackup() {
    if (!backup) return
    setFileBusy(true)
    setError('')
    setMessage('')
    try {
      const stamp = backup.created.replace(/[:.]/g, '-')
      if (await shareTextFile(`bluepilot-settings-${stamp}.json`, serializeDisplayBackup(backup), 'application/json', 'Export settings backup')) {
        setMessage('Settings backup exported.')
      }
    } catch {
      setError('Could not export the settings backup.')
    } finally {
      setFileBusy(false)
    }
  }

  function removeBackup() {
    if (!backup || !mayRemove) return
    setError('')
    setMessage('')
    try {
      storeLibrary(recovery ? { ...library, recoveries: library.recoveries.filter(entry => entry !== recovery) } :
        { ...library, saved: library.saved.filter(entry => entry !== saved) })
      setSelection('')
      setRemoving(false)
      setMessage('Backup deleted from this phone.')
    } catch {
      setError('Could not delete the saved backup.')
    }
  }

  async function restore() {
    if (!connection || !settings || !backup || !canRestore || saving || fileBusy) return
    setSaving(true)
    setRestoreProgress(0)
    setMessage('')
    setError('')
    let applied = 0
    let next = library
    try {
      const latest = await connection.getSettings(undefined, true)
      if (live.current !== connection) throw new Error('The active comma changed.')
      if (!restoreReviewMatches(backup, settings, latest)) {
        setLoaded({ source: connection, catalog: latest })
        setMessage('Device settings changed after review. Review the updated changes before applying them.')
        return
      }
      const { items } = reviewDisplayBackup(backup, latest)
      if (saved && !pending && !recovery && items.some(item => item.state !== 'same' && item.state !== 'incompatible')) {
        try {
          next = { ...library, recoveries: [{
            device: connection.identity, backup: { created: new Date().toISOString(), values: snapshotSettings(latest) },
            target: saved.id,
          }, ...library.recoveries.filter(entry => entry.device !== connection.identity)] }
          storeLibrary(next)
        } catch {
          setError('Could not save the current settings on this phone. Free storage and retry the restore.')
          return
        }
      }
      const { restored, skipped } = await restoreSettings(backup, latest, async (item, value) => {
        if (live.current !== connection) throw new Error('The active comma changed.')
        const result = await connection.setSetting(item, value, true)
        if (settingsItems(result).find(control => control.key === item.key)?.value === value) setRestoreProgress(++applied)
        if (live.current !== connection) throw new Error('The active comma changed.')
        return result
      }, catalog => setLoaded({ source: connection, catalog }))
      if (next.recoveries.some(entry => entry.device === connection.identity && entry.target)) {
        try {
          storeLibrary({ ...next, recoveries: next.recoveries.map(entry =>
            entry.device === connection.identity ? { device: entry.device, backup: entry.backup } : entry) })
        } catch {
          setError('The device confirmed the restore. Companion could not update the saved recovery status.')
        }
      }
      const result = restored ? `Restored ${restored} ${restored === 1 ? 'setting' : 'settings'}.` :
        'No settings needed updating.'
      setMessage(skipped ? `${result} Skipped ${skipped} unavailable or incompatible ${skipped === 1 ? 'setting' : 'settings'}.` : result)
      setConfirming(false)
    } catch (cause) {
      const conflict = cause instanceof SettingsChanged ? ` ${cause.message}` : ''
      setError(`Restore paused after ${applied} confirmed ${applied === 1 ? 'change' : 'changes'}.${conflict} Review the remaining changes and retry.`)
      const latest = live.current === connection ? await connection.getSettings().catch(() => null) : null
      if (live.current === connection) setLoaded(latest ? { source: connection, catalog: latest } : null)
      setConfirming(false)
    } finally {
      setRestoreProgress(null)
      setSaving(false)
    }
  }

  const panel = settings?.panels.find(item => item.id === location.panel) ?? null
  const sub = panel?.sections.flatMap(section => section.subPanels).find(item => item.id === location.sub) ?? null
  const query = filter.trim()
  const matches = settings && query ? searchSettings(settings, query) : []
  const busy = saving || fileBusy
  const openPanel = (target: SettingsPanel, targetSub?: SubPanel) => {
    setFilter('')
    onLocation({ panel: target.id, sub: targetSub?.id ?? null }, false)
  }

  const confirmation = (item: DeviceSetting) => attesting?.item.handle === item.handle &&
    <ConfirmAction title={`Change ${item.label}?`} description={item.attestation ?? ''} action="I understand, change it" busy={saving}
                   onCancel={() => setAttesting(null)} onConfirm={() => void change(attesting.item, attesting.value)} />

  return <Inline.Provider value={confirmation}>
    <Segments label="Settings section" options={[['display', 'Preferences'], ['backups', 'Backups'], ['app', 'App']]}
              value={view} onChange={onViewChange} />
    {view === 'display' && <section aria-label="Device settings" className="device-settings">
      {!panel && (connection || !liveLink) && <div className="section-heading">
        <h2>Device settings</h2>
        {connection && settings && <button className="text-button" type="button" disabled={busy}
                                           onClick={() => setRetry(value => value + 1)}>Refresh</button>}
      </div>}
      {!connection && liveLink && <DrivingSettingsView link={liveLink} active={active} />}
      {!connection && !liveLink && <p>Connect to a parked comma over Bluetooth to view and edit its device settings.</p>}
      {connection && !settings && !error && <p role="status">Loading settings from the comma…</p>}
      {settings && !panel && <>
        <label className="field settings-search">Find a setting
          <input type="search" value={filter} onChange={event => setFilter(event.target.value)} placeholder="Search all device settings" />
        </label>
        {query ? <SearchResults matches={matches} saving={busy} onChange={request} onOpen={openPanel} /> :
          settings.panels.length ? <CategoryHome settings={settings} onOpen={target => openPanel(target)} /> :
          <p className="settings-empty">This comma has no compatible settings to display.</p>}
      </>}
      {settings && panel && !sub && <div className="settings-panel-view">
        <ScreenBack title="All settings" onBack={() => onLocation({ panel: null, sub: null }, true)} />
        <header className="settings-panel-head">
          <PanelIcon name={panel.icon} />
          <div><h2>{panel.label}</h2>{panel.description && <p>{panel.description}</p>}</div>
        </header>
        {panel.sections.map(section => <SectionView key={section.id} settings={settings} section={section} saving={busy}
          onChange={request} onSub={target => onLocation({ panel: panel.id, sub: target.id }, false)} />)}
      </div>}
      {settings && panel && sub && <div className="settings-panel-view">
        <ScreenBack title={panel.label} onBack={() => onLocation({ panel: panel.id, sub: null }, true)} />
        <header className="settings-panel-head">
          <PanelIcon name={panel.icon} />
          <div><h2>{sub.label}</h2><p>{panel.label}</p></div>
        </header>
        {!subPanelOpen(settings, sub) && sub.reason && <ScreenMessage title="These settings are inactive">
          <p>{sub.reason}</p>
        </ScreenMessage>}
        <section className="settings-section" aria-label={sub.label}>
          <SettingsList items={sub.items} saving={busy} onChange={request} />
        </section>
      </div>}
    </section>}
    {view === 'backups' && <section aria-label="Settings backup" className="backup-panel">
      <h2>Settings backup</h2>
      <p>Save a copy of your device settings on this phone. Restore it over Bluetooth while parked.</p>
      {pending && !confirming && !imported && !removing && restoreProgress === null && <ScreenMessage title="Restore interrupted">
        <p>Review the remaining changes or return to the settings saved before this restore.</p>
        <div className="button-row">
          <button className="compact" type="button" disabled={fileBusy || !settings}
                  onClick={() => void openRestoreReview(pending)}>Review remaining changes</button>
          <button className="secondary compact" type="button" disabled={fileBusy || !settings}
                  onClick={() => void openRestoreReview(recoveryKey(deviceIdentity))}>Review recovery copy</button>
        </div>
      </ScreenMessage>}
      {backup && <label className="field">Saved backup
        <select value={recovery ? recoveryKey(recovery.device) : saved?.id} disabled={saving || fileBusy || confirming || removing}
                onChange={event => { setSelection(event.target.value); setMessage(''); setError('') }}>
          {library.saved.map(entry => <option key={entry.id} value={entry.id}>{backupDate(entry.backup)}</option>)}
          {library.recoveries.map(entry => <option key={recoveryKey(entry.device)} value={recoveryKey(entry.device)}>
            {entry === currentRecovery ? 'Before last restore' : 'Other recovery copy'} · {backupDate(entry.backup)}
          </option>)}
        </select>
      </label>}
      {backup && <p className="freshness-note">{Object.keys(backup.values).length} device settings</p>}
      {recovery && recovery !== currentRecovery && <p>Export this recovery copy as a portable backup.</p>}
      {confirming && backup && <>
        <BackupReview backup={backup} settings={settings} />
        {(reviewHasChanges || reviewingPending) ? <ConfirmAction title={reviewHasChanges ? 'Restore saved preferences?' : 'Finish reviewing this restore?'}
          action={reviewHasChanges ? 'Restore device settings' : 'Verify and finish'}
          description={recovery ? 'Each compatible change is confirmed by the comma.' :
            'Companion saves a recovery copy of your current settings before applying changes.'} busy={saving}
          onCancel={() => setConfirming(false)} onConfirm={() => void restore()} /> : <>
          <p>There are no compatible changes to apply.</p>
          <button className="secondary compact" type="button" onClick={() => setConfirming(false)}>Done</button>
        </>}
      </>}
      {restoreProgress !== null && <p className="restore-progress" role="status">
        Restoring over Bluetooth · {restoreProgress} {restoreProgress === 1 ? 'change' : 'changes'} confirmed
      </p>}
      {imported && <div className="backup-import" aria-label="Imported backup">
        <h3>Review imported backup</h3>
        <p>{new Date(imported.created).toLocaleString()} · {Object.keys(imported.values).length} device settings</p>
        <BackupReview backup={imported} settings={settings} />
        <div className="button-row">
          <button className="secondary compact" type="button" onClick={() => setImported(null)}>Cancel import</button>
          <button className="compact" type="button" onClick={() => saveBackup(imported, 'Imported backup saved.')}>Save imported backup</button>
        </div>
      </div>}
      {removing && <ConfirmAction title={recovery ? 'Delete this recovery copy?' : 'Delete this saved backup?'}
        description={recovery?.target ? 'This also removes the option to resume that pairing’s interrupted restore.' :
          'This removes the copy stored in Companion.'}
        action="Delete backup" busy={false} onCancel={() => setRemoving(false)} onConfirm={removeBackup} />}
      {!confirming && !imported && !removing && <div className="button-row backup-actions">
        <button className="secondary compact" type="button" disabled={!settings || saving || fileBusy} onClick={() => void createBackup()}>
          Save settings backup
        </button>
        {backup && !pending && <button className="compact" type="button" disabled={!settings || !canRestore || saving || fileBusy}
                           onClick={() => void openRestoreReview()}>Review restore</button>}
        <button className="secondary compact" type="button" disabled={saving || fileBusy} onClick={() => filePicker.current?.click()}>
          Import backup
        </button>
        {backup && <button className="secondary compact" type="button" disabled={saving || fileBusy}
                           onClick={() => void exportBackup()}>Export backup</button>}
        {mayRemove && <button className="text-button" type="button" disabled={saving || fileBusy}
                                                  onClick={() => setRemoving(true)}>Delete backup</button>}
      </div>}
      <input ref={filePicker} type="file" aria-label="Settings backup file" accept=".json,application/json" hidden onChange={event => {
        const file = event.target.files?.[0]
        event.target.value = ''
        if (file) void importBackup(file)
      }} />
    </section>}
    {view === 'app' && <section>
      <h2>BluePilot Companion</h2>
      <button className="secondary" type="button" onClick={onDemo}>{demo ? 'Exit demo' : 'Explore demo'}</button>
    </section>}
    {error && <div className="inline-feedback error" role="alert">{error}
      {connection && !settings && view !== 'app' && <button className="text-button" type="button" disabled={saving || fileBusy}
                                                            onClick={() => setRetry(value => value + 1)}>Reload settings</button>}
    </div>}
    {message && <div className="inline-feedback" role="status">{message}</div>}
  </Inline.Provider>
}
