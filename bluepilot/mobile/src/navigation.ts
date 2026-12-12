import type { CatalogRoute, Tab } from './companionApi'
import type { DeviceTool } from './DeviceTools'

export type RouteSource = 'comma' | 'cloud' | 'downloads'
export type SettingsSection = 'display' | 'backups' | 'app'
export type TransferSection = 'activity' | 'storage'

export type Screen = {
  tab: Tab
  tool: DeviceTool | null
  source: RouteSource
  drive: { identity: string; route: CatalogRoute } | null
  uploadedDrive: string | null
  download: string | null
  managingDrive: boolean
  settings: SettingsSection
  // The settings panel and sub-panel open under Preferences (ids from the comma's catalog), or null for the categories
  settingsPanel: string | null
  settingsSub: string | null
  transfers: TransferSection
}

export const HOME: Screen = {
  tab: 'home', tool: null, source: 'comma', drive: null, uploadedDrive: null, download: null,
  managingDrive: false, settings: 'display', settingsPanel: null, settingsSub: null, transfers: 'activity',
}

type History = { entries: Screen[]; index: number }
const HISTORY_LIMIT = 50

export function startHistory(screen: Screen = HOME): History {
  return { entries: [screen], index: 0 }
}

export function moveHistory(history: History, step: -1 | 1): History {
  const index = history.index + step
  return index < 0 || index >= history.entries.length ? history : { ...history, index }
}

function sameScreen(a: Screen, b: Screen) {
  return (Object.keys(HOME) as (keyof Screen)[]).every(key => a[key] === b[key])
}

export function openScreen(history: History, patch: Partial<Screen>, parent = false): History {
  const screen = { ...history.entries[history.index], ...patch }
  if (sameScreen(screen, history.entries[history.index])) return history
  const previous = history.entries[history.index - 1]
  if (parent && previous && sameScreen(previous, screen)) return moveHistory(history, -1)
  const entries = [...history.entries.slice(0, history.index + 1), screen].slice(-HISTORY_LIMIT)
  return { entries, index: entries.length - 1 }
}
