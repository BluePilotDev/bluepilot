import { Capacitor, registerPlugin } from '@capacitor/core'
import type { Tab } from './companionApi'

const NativeTabs = registerPlugin<{ select(options: { tab: Tab }): Promise<void>; reveal(): Promise<void> }>('CompanionTabs')

/** Keeps the native tab bar on the tab the page shows, when the page changes tab itself (a Home shortcut, a link). */
export function syncNativeTab(tab: Tab) {
  if (!Capacitor.isNativePlatform()) return
  NativeTabs.select({ tab }).catch(() => undefined)
}

/** Shows the native tab bar, which stays hidden while the splash is up. The app reveals it itself after 4 s. */
export function revealNativeTabs() {
  if (!Capacitor.isNativePlatform()) return
  NativeTabs.reveal().catch(() => undefined)
}
