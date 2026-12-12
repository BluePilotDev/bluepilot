/** The math behind dragging a bottom sheet down to close it, as UIKit's sheets behave. */

/** A pull past this share of the sheet's height closes it when let go slowly. */
export const DISMISS_SHARE = 0.3
/** A downward flick faster than this (px per ms) closes it from any distance past FLING_MIN. */
export const FLING_SPEED = 0.5
export const FLING_MIN = 12

/** Where the sheet sits for a finger travel of `dy`: it follows down, and resists being pulled up. */
export function sheetOffset(dy: number) {
  return dy >= 0 ? dy : -Math.sqrt(-dy) * 2
}

/** Whether a release at `offset` px down, moving at `velocity` px/ms (down positive), closes the sheet. */
export function shouldDismiss(offset: number, velocity: number, height: number) {
  if (offset <= 0) return false
  if (velocity >= FLING_SPEED && offset >= FLING_MIN) return true
  if (velocity <= -FLING_SPEED / 2) return false // flicked back up
  return offset >= height * DISMISS_SHARE
}

/** How long the sheet takes to slide the rest of the way out, from its speed when let go: 150 to 300 ms. */
export function dismissDuration(remaining: number, velocity: number) {
  const ms = velocity > 0 ? remaining / velocity : 300
  return Math.round(Math.min(300, Math.max(150, ms)))
}

/** Velocity (px/ms) over the last samples, which are [time ms, y px], oldest first. */
export function releaseVelocity(samples: [number, number][], window = 80) {
  if (samples.length < 2) return 0
  const [lastTime, lastY] = samples[samples.length - 1]
  let first = samples[samples.length - 2]
  for (let index = samples.length - 2; index >= 0; index--) {
    if (lastTime - samples[index][0] > window) break
    first = samples[index]
  }
  const dt = lastTime - first[0]
  return dt > 0 ? (lastY - first[1]) / dt : 0
}
