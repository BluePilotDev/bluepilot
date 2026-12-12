// The comma's settings catalog, revision 2: sunnylink's panels, sections and sub-panels with their items,
// generated on the comma (bluepilot/backend/companion_settings.py). Nothing here names a setting.

export const SETTINGS_REVISION = 2
export const WRITE = 73
export const RESTORE = 74
export const CUSTOM_COLOR = 75
export const TEXT = 76
/** The most UTF-8 bytes one text write carries. */
export const MAX_TEXT_BYTES = 400
const MAX_SHOWN_TEXT = 4096

export type SettingValue = boolean | number | string
export type SettingOption = { wire: number; value: SettingValue; label: string; disabledReason?: string }
type SettingBase = {
  handle: number; key: string; label: string; description?: string; details?: string; disabledReason: string | null
  restorable?: boolean; driving?: boolean; restart?: boolean; readOnly?: boolean; attestation?: string; parent?: number; unit?: string
  /** Changing it while driving needs the driver's confirmation; the comma refuses it otherwise. */
  confirm?: boolean
}
export type DeviceSetting = SettingBase & (
  { kind: 'toggle'; value: boolean } |
  { kind: 'buttons' | 'choice'; value: SettingValue; options: SettingOption[]; customColor?: number } |
  { kind: 'number'; value: number; min: number; max: number; step: number } |
  // A setting typed in: a whole number, a number or text. JSON is shown read only.
  { kind: 'text'; format: 'int' | 'float'; value: number } |
  { kind: 'text'; format: 'string' | 'json'; value: string }
)
export type SubPanel = {
  id: string; label: string; items: DeviceSetting[]
  trigger?: { handle: number; equals: SettingValue }; reason?: string
}
export type CatalogSection = { id: string; title: string; description?: string; items: DeviceSetting[]; subPanels: SubPanel[] }
export type SettingsPanel = { id: string; label: string; icon: string; description: string; count: number; sections: CatalogSection[] }
export type SettingsCatalog = {
  revision: 2
  compactWrites: true
  restoreInactive: boolean
  writeRevision?: number
  panels: SettingsPanel[]
}
export type SettingsIndex = Omit<SettingsCatalog, 'panels'> & { panels: Omit<SettingsPanel, 'sections'>[] }

export class SettingsChanged extends Error {}
/** The comma refused a write and said why. */
export class SettingRefused extends Error {}

const INVALID = 'Invalid settings catalog from the comma.'
const MAX_WRITE_REVISION = 2 ** 24 - 1

function object(value: unknown): value is Record<string, unknown> {
  return value !== null && typeof value === 'object' && !Array.isArray(value)
}

function list<T>(value: unknown, parse: (entry: Record<string, unknown>) => T | null): T[] {
  if (value === undefined) return []
  if (!Array.isArray(value)) throw new Error(INVALID)
  return value.flatMap(entry => {
    if (!object(entry)) throw new Error(INVALID)
    const parsed = parse(entry)
    return parsed === null ? [] : [parsed]
  })
}

function text(value: unknown): string {
  if (typeof value !== 'string' || !value.trim()) throw new Error('Invalid settings label from the comma.')
  return value
}

function optionalText(value: unknown): string | undefined {
  return typeof value === 'string' && value.trim() ? value : undefined
}

function uint(value: unknown, max: number): value is number {
  return typeof value === 'number' && Number.isInteger(value) && value >= 0 && value <= max
}

function int32(value: unknown): value is number {
  return typeof value === 'number' && Number.isInteger(value) && value >= -(2 ** 31) && value < 2 ** 31
}

function textValueValid(format: string, value: unknown) {
  if (format === 'int') return int32(value)
  if (format === 'float') return typeof value === 'number' && Number.isFinite(value)
  return typeof value === 'string' && value.length <= MAX_SHOWN_TEXT
}

/** The value typed text names for a text setting, or undefined if it isn't one. */
export function parseTextValue(setting: Extract<DeviceSetting, { kind: 'text' }>, text: string): SettingValue | undefined {
  if (setting.format === 'int') {
    if (!/^\s*[+-]?\d{1,10}\s*$/.test(text)) return undefined
    const value = Number(text)
    return int32(value) ? value : undefined
  }
  if (setting.format === 'float') {
    if (!text.trim()) return undefined
    const value = Number(text)
    return Number.isFinite(value) && Math.abs(value) < 1e9 ? value : undefined
  }
  if (setting.format === 'string') return typedText(text) ? text : undefined
  return undefined
}

function typedText(value: unknown): value is string {
  return typeof value === 'string' && new TextEncoder().encode(value).length <= MAX_TEXT_BYTES && !/[\x00-\x1f\x7f]/.test(value)
}

export function namedSettingValue(value: unknown): value is string {
  return typeof value === 'string' && value.length <= 128 && !/[\x00-\x1f\x7f]/.test(value)
}

export function scalarSettingValue(value: unknown): value is SettingValue {
  return typeof value === 'boolean' || (typeof value === 'number' && Number.isFinite(value)) || namedSettingValue(value)
}

function versionCheck(value: Record<string, unknown>) {
  if (value.revision === 1) throw new Error('Update BluePilot on the comma to edit its settings from this Companion app.')
  if (value.revision !== SETTINGS_REVISION) throw new Error('This device settings format needs a newer Companion app.')
}

function writeRevision(value: unknown) {
  return uint(value, MAX_WRITE_REVISION) && value > 0 ? { writeRevision: value } : {}
}

function parseItem(item: Record<string, unknown>, handles: Set<number>, keys: Set<string>): DeviceSetting | null {
  if (item.kind !== 'toggle' && item.kind !== 'buttons' && item.kind !== 'choice' && item.kind !== 'number' && item.kind !== 'text') return null
  const key = text(item.key)
  if (!uint(item.handle, 2 ** 24 - 1) || item.handle === 0 || handles.has(item.handle) || keys.has(key)) {
    throw new Error('Invalid settings identifiers from the comma.')
  }
  handles.add(item.handle)
  keys.add(key)
  const base: SettingBase = {
    handle: item.handle, key, label: text(item.label),
    disabledReason: item.disabledReason === null ? null : text(item.disabledReason),
  }
  const description = optionalText(item.description)
  const details = optionalText(item.details)
  const unit = optionalText(item.unit)
  const attestation = optionalText(item.attestation)
  Object.assign(base, description ? { description } : {}, details ? { details } : {}, unit ? { unit } : {},
    attestation ? { attestation } : {}, uint(item.parent, 2 ** 24 - 1) ? { parent: item.parent } : {})
  for (const flag of ['restorable', 'driving', 'restart', 'readOnly', 'confirm'] as const) {
    if (item[flag] === true) base[flag] = true
  }
  if (item.kind === 'toggle') {
    if (typeof item.value !== 'boolean') throw new Error('Invalid setting value from the comma.')
    return { ...base, kind: 'toggle', value: item.value }
  }
  if (item.kind === 'text') {
    const format = item.format
    if (format === 'int' || format === 'float') {
      if (!textValueValid(format, item.value)) throw new Error('Invalid setting value from the comma.')
      return { ...base, kind: 'text', format, value: item.value as number }
    }
    if (format !== 'string' && format !== 'json') return null
    if (!textValueValid(format, item.value)) throw new Error('Invalid setting value from the comma.')
    return { ...base, kind: 'text', format, value: item.value as string, ...(format === 'json' ? { readOnly: true } : {}) }
  }
  if (item.kind === 'number') {
    const { min, max, step, value } = item
    if (typeof min !== 'number' || typeof max !== 'number' || typeof step !== 'number' || typeof value !== 'number' ||
        ![min, max, step, value].every(Number.isFinite) || step <= 0 || max <= min || (max - min) / step >= 2 ** 31) {
      throw new Error('Invalid setting range from the comma.')
    }
    return { ...base, kind: 'number', value, min, max, step }
  }
  if (!scalarSettingValue(item.value)) throw new Error('Invalid setting value from the comma.')
  const options = list(item.options, option => {
    if (!int32(option.wire) || !scalarSettingValue(option.value)) throw new Error('Invalid settings option from the comma.')
    const reason = optionalText(option.disabledReason)
    return { wire: option.wire, value: option.value, label: typeof option.label === 'string' && option.label ? option.label : String(option.value),
      ...(reason ? { disabledReason: reason } : {}) }
  })
  if (!options.length || new Set(options.map(option => option.wire)).size !== options.length ||
      new Set(options.map(option => JSON.stringify(option.value))).size !== options.length) {
    throw new Error('Invalid settings option from the comma.')
  }
  return { ...base, kind: item.kind, value: item.value, options, ...(uint(item.customColor, 255) ? { customColor: item.customColor } : {}) }
}

function parsePanelSections(sections: unknown, handles: Set<number>, keys: Set<string>): CatalogSection[] {
  return list(sections, section => {
    const items = list(section.items, item => parseItem(item, handles, keys))
    const subPanels = list(section.subPanels, sub => {
      const subItems = list(sub.items, item => parseItem(item, handles, keys))
      if (!subItems.length) return null
      const trigger = object(sub.trigger) && uint(sub.trigger.handle, 2 ** 24 - 1) && scalarSettingValue(sub.trigger.equals) ?
        { trigger: { handle: sub.trigger.handle, equals: sub.trigger.equals }, ...(optionalText(sub.reason) ? { reason: String(sub.reason) } : {}) } : {}
      return { id: text(sub.id), label: text(sub.label), items: subItems, ...trigger }
    })
    if (!items.length && !subPanels.length) return null
    const description = optionalText(section.description)
    return { id: text(section.id), title: text(section.title), ...(description ? { description } : {}), items, subPanels }
  })
}

export function parseSettingsIndex(value: unknown): SettingsIndex {
  if (!object(value)) throw new Error(INVALID)
  versionCheck(value)
  const ids = new Set<string>()
  return {
    revision: SETTINGS_REVISION, compactWrites: true, restoreInactive: value.restoreInactive === true, ...writeRevision(value.writeRevision),
    panels: list(value.panels, panel => {
      const id = text(panel.id)
      if (ids.has(id) || !uint(panel.count, 10_000)) throw new Error(INVALID)
      ids.add(id)
      return { id, label: text(panel.label), icon: typeof panel.icon === 'string' ? panel.icon : id,
        description: typeof panel.description === 'string' ? panel.description : '', count: panel.count }
    }),
  }
}

/** One panel document (command 17 with the panel's number) checked against its index entry. */
export function parseSettingsPanel(value: unknown, expected: string): unknown {
  if (!object(value)) throw new Error(INVALID)
  versionCheck(value)
  if (value.panel !== expected) throw new Error('The comma changed its settings while they loaded. Reload to continue.')
  return value.sections
}

/** The whole catalog, as Companion assembles it from the index and each panel (and as the demo stores it). */
export function parseSettings(value: unknown): SettingsCatalog {
  if (!object(value)) throw new Error(INVALID)
  const index = parseSettingsIndex({ ...value, panels: Array.isArray(value.panels) ?
    value.panels.map(panel => object(panel) ? { ...panel, sections: undefined } : panel) : value.panels })
  const handles = new Set<number>()
  const keys = new Set<string>()
  const panels = (value.panels as Record<string, unknown>[]).map((panel, number) => {
    const sections = parsePanelSections(panel.sections, handles, keys)
    const count = sections.reduce((total, section) =>
      total + section.items.length + section.subPanels.reduce((sum, sub) => sum + sub.items.length, 0), 0)
    return { ...index.panels[number], count, sections }
  }).filter(panel => panel.sections.length > 0)
  return { ...index, panels }
}

export function sectionItems(section: CatalogSection) {
  return [...section.items, ...section.subPanels.flatMap(sub => sub.items)]
}

export function panelItems(panel: SettingsPanel) {
  return panel.sections.flatMap(sectionItems)
}

export function settingsItems(settings: SettingsCatalog) {
  return settings.panels.flatMap(panelItems)
}

export function subPanelOpen(settings: SettingsCatalog, sub: SubPanel) {
  if (!sub.trigger) return true
  const trigger = settingsItems(settings).find(item => item.handle === sub.trigger?.handle)
  return trigger !== undefined && settingEquals(trigger.value, sub.trigger.equals)
}

export function settingEquals(left: SettingValue, right: SettingValue) {
  if (typeof left === 'boolean' || typeof right === 'boolean') {
    return typeof left !== 'string' && typeof right !== 'string' && Boolean(left) === Boolean(right)
  }
  return left === right
}

function decimals(step: number) {
  const digits = String(step).split('.')[1]
  return digits ? digits.length : 0
}

export function numberSteps(setting: Extract<DeviceSetting, { kind: 'number' }>, value: number) {
  const steps = (value - setting.min) / setting.step
  const rounded = Math.round(steps)
  return Math.abs(steps - rounded) < 1e-6 && rounded >= 0 && setting.min + rounded * setting.step <= setting.max + 1e-9 ? rounded : undefined
}

export function numberValue(setting: Extract<DeviceSetting, { kind: 'number' }>, steps: number) {
  return Number((setting.min + steps * setting.step).toFixed(decimals(setting.step)))
}

export function formatSettingValue(setting: DeviceSetting, value: SettingValue) {
  if (setting.kind === 'toggle') return value ? 'On' : 'Off'
  if (setting.kind === 'text') return value === '' ? 'Not set' : String(value)
  if (setting.kind === 'number' && typeof value === 'number') {
    const shown = value.toFixed(decimals(setting.step))
    return setting.unit ? `${shown} ${setting.unit}` : shown
  }
  if (setting.kind !== 'number') {
    const option = setting.options.find(entry => entry.value === value)
    if (option) return option.label
    if (typeof value === 'string' && /^#[0-9A-F]{6}$/i.test(value)) return `Custom ${value.toUpperCase()}`
  }
  return value === '' ? 'Off' : String(value)
}

export function customColorArgument(setting: DeviceSetting, value: unknown): number | undefined {
  if (setting.kind === 'toggle' || setting.kind === 'number' || setting.kind === 'text' || setting.customColor === undefined ||
      typeof value !== 'string' || !/^#[0-9A-F]{6}$/.test(value)) return undefined
  const rgb = Number.parseInt(value.slice(1), 16)
  return Math.max(rgb >> 16, (rgb >> 8) & 255, rgb & 255) >= setting.customColor ? rgb : undefined
}

/** The setting can hold this value on this comma (whatever its current availability). */
export function supportsSettingValue(setting: DeviceSetting, value: unknown): value is SettingValue {
  if (setting.kind === 'toggle') return typeof value === 'boolean'
  if (setting.kind === 'number') return typeof value === 'number' && numberSteps(setting, value) !== undefined
  if (setting.kind === 'text') {
    if (setting.format === 'int') return int32(value)
    if (setting.format === 'float') return typeof value === 'number' && Number.isFinite(value) && Math.abs(value) < 1e9
    return setting.format === 'string' && typedText(value)
  }
  return setting.options.some(option => option.value === value) || customColorArgument(setting, value) !== undefined
}

function optionAllowed(setting: DeviceSetting, value: unknown) {
  return setting.kind === 'toggle' || setting.kind === 'number' || setting.kind === 'text' ||
    !setting.options.some(option => option.value === value && option.disabledReason)
}

export function allowsSettingValue(setting: DeviceSetting, value: unknown): value is SettingValue {
  return setting.disabledReason === null && !setting.readOnly && supportsSettingValue(setting, value) && optionAllowed(setting, value)
}

export function canRestoreInactive(catalog: SettingsCatalog, setting: DeviceSetting) {
  return catalog.restoreInactive && setting.disabledReason !== null && setting.restorable === true && !setting.readOnly
}

/** The command, handle and 4-byte value that write this value. */
export function settingsWrite(setting: DeviceSetting, value: SettingValue, restoreInactive = false) {
  if (setting.readOnly || !supportsSettingValue(setting, value) || (setting.disabledReason !== null && !restoreInactive) ||
      (!restoreInactive && !optionAllowed(setting, value))) {
    throw new Error(setting.disabledReason ?? 'This value is unavailable on the comma.')
  }
  if (setting.kind === 'text') {
    return { operation: TEXT, handle: setting.handle, payload: new TextEncoder().encode(String(value)) }
  }
  const option = setting.kind === 'buttons' || setting.kind === 'choice' ? setting.options.find(entry => entry.value === value) : undefined
  const color = option === undefined && setting.disabledReason === null ? customColorArgument(setting, value) : undefined
  const wire = setting.kind === 'toggle' ? Number(value) : setting.kind === 'number' ? numberSteps(setting, value as number) :
    option?.wire ?? color
  if (wire === undefined) throw new Error('This choice is unavailable on the comma.')
  const operation = color !== undefined ? CUSTOM_COLOR : restoreInactive && setting.disabledReason !== null ? RESTORE : WRITE
  const payload = new Uint8Array(4)
  new DataView(payload.buffer).setInt32(0, wire)
  return { operation, handle: setting.handle, payload }
}

function applyRow<T extends DeviceSetting>(item: T, rows: Map<number, unknown[]>): T {
  const row = rows.get(item.handle)
  if (!row) throw new Error('A setting was missing from the comma’s readback.')
  const value = row[1]
  const valid = item.kind === 'toggle' ? typeof value === 'boolean' : item.kind === 'number' ?
    typeof value === 'number' && Number.isFinite(value) : item.kind === 'text' ? textValueValid(item.format, value) : scalarSettingValue(value)
  if (!valid || (row[2] !== null && typeof row[2] !== 'string')) throw new Error('Invalid settings readback from the comma.')
  const next = { ...item, value, disabledReason: row[2] as string | null }
  if (row[3] === 1) next.restorable = true
  else delete next.restorable
  return next
}

function readbackRows(values: unknown) {
  if (!Array.isArray(values)) throw new Error('Invalid settings readback from the comma.')
  const rows = new Map<number, unknown[]>()
  for (const row of values) {
    if (!Array.isArray(row) || row.length < 3 || row.length > 4 || !uint(row[0], 2 ** 24 - 1) || rows.has(row[0])) {
      throw new Error('Invalid settings readback from the comma.')
    }
    rows.set(row[0], row)
  }
  return rows
}

function applyRows(catalog: SettingsCatalog, rows: Map<number, unknown[]>): SettingsCatalog {
  const update = (item: DeviceSetting) => applyRow(item, rows)
  return {
    ...catalog,
    panels: catalog.panels.map(panel => ({
      ...panel,
      sections: panel.sections.map(section => ({
        ...section, items: section.items.map(update),
        subPanels: section.subPanels.map(sub => ({ ...sub, items: sub.items.map(update) })),
      })),
    })),
  }
}

export function mergeSettingsState(catalog: SettingsCatalog, reply: unknown): SettingsCatalog {
  if (!object(reply) || !uint(reply.writeRevision, MAX_WRITE_REVISION) || reply.writeRevision === 0) {
    throw new Error('Invalid settings readback from the comma.')
  }
  return applyRows({ ...catalog, writeRevision: reply.writeRevision }, readbackRows(reply.values))
}

/** A setting the comma applies while the car drives, and the settings panel it belongs to. */
export type DrivingSetting = DeviceSetting & { group: string }
/** What the live (driving) link lists: the settings it may change, and the label and panel of every other one. */
export type DrivingSettings = { items: DrivingSetting[]; parked: { handle: number; label: string; group: string }[] }

export function parseDrivingSettings(value: unknown): DrivingSettings {
  if (!object(value) || value.revision !== 1 || !Array.isArray(value.items)) throw new Error('This comma’s driving settings need a newer Companion app.')
  const handles = new Set<number>()
  const keys = new Set<string>()
  const items = list(value.items, item => {
    const parsed = parseItem(item, handles, keys)
    // The live link writes plain values only: no typed text, no custom path color.
    return parsed && parsed.kind !== 'text' ? { ...parsed, group: text(item.group) } as DrivingSetting : null
  })
  const parked = list(value.parked, item => {
    if (!uint(item.handle, 2 ** 24 - 1) || handles.has(item.handle)) throw new Error('Invalid settings identifiers from the comma.')
    handles.add(item.handle)
    return { handle: item.handle, label: text(item.label), group: text(item.group) }
  })
  return { items, parked }
}

/** Live link writes: op 8 says the driver confirmed the change, and is the only one the comma takes for a confirm setting. */
export const LIVE_WRITE = 6
export const LIVE_WRITE_CONFIRMED = 8

export function drivingWrite(setting: DrivingSetting, value: SettingValue, confirmed: boolean) {
  if (setting.confirm && !confirmed) throw new Error('Confirm this change first: it changes how the car drives.')
  const { operation, handle, payload } = settingsWrite(setting, value)
  if (operation !== WRITE) throw new Error('Park the comma to set this value.')
  return { operation: confirmed ? LIVE_WRITE_CONFIRMED : LIVE_WRITE, handle, payload }
}

/** The driving settings after a write's reply: every one's new value and state, or the comma's reason for refusing it. */
export function mergeDrivingState(settings: DrivingSettings, reply: unknown): DrivingSettings {
  if (object(reply) && typeof reply.error === 'string' && reply.error.trim()) throw new SettingRefused(reply.error)
  if (!object(reply)) throw new Error('Invalid settings readback from the comma.')
  const rows = readbackRows(reply.rows)
  return { ...settings, items: settings.items.map(item => applyRow(item, rows)) }
}

export type SettingMatch = { panel: SettingsPanel; section: CatalogSection; sub?: SubPanel; item: DeviceSetting }

export function locateSettings(settings: SettingsCatalog): SettingMatch[] {
  return settings.panels.flatMap(panel => panel.sections.flatMap(section => [
    ...section.items.map(item => ({ panel, section, item })),
    ...section.subPanels.flatMap(sub => sub.items.map(item => ({ panel, section, sub, item }))),
  ]))
}

export function searchSettings(settings: SettingsCatalog, query: string): SettingMatch[] {
  const words = query.trim().toLowerCase().split(/\s+/).filter(Boolean)
  if (!words.length) return []
  return locateSettings(settings).filter(({ panel, section, sub, item }) => {
    const haystack = [panel.label, section.title, sub?.label ?? '', item.label, item.description ?? '', item.key].join(' ').toLowerCase()
    return words.every(word => haystack.includes(word))
  })
}
