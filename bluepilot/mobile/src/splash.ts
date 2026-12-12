import { revealNativeTabs } from './nativeTabs'

/** How long the logo stays up at least, counted from the page starting, so it reads as a splash and not a flash. */
const MINIMUM_MS = 900
const FADE_MS = 350

/** Fades out the splash index.html draws, once the app has painted, and brings in the native tab bar with it. */
export function dismissSplash() {
  const splash = document.getElementById('splash')
  if (!splash) {
    revealNativeTabs()
    return
  }
  const wait = Math.max(0, MINIMUM_MS - performance.now())
  requestAnimationFrame(() => setTimeout(() => {
    splash.classList.add('leaving')
    revealNativeTabs()
    setTimeout(() => splash.remove(), FADE_MS + 50)
  }, wait))
}
