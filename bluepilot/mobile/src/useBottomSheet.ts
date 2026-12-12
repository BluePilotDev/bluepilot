import { useCallback, useEffect, useRef } from 'react'
import { dismissDuration, releaseVelocity, sheetOffset, shouldDismiss } from './sheetGesture'

const reducedMotion = () => window.matchMedia?.('(prefers-reduced-motion: reduce)').matches ?? false
const SETTLE = 'transform .32s cubic-bezier(.2, .8, .2, 1)'

/**
 * Makes a bottom sheet close the way a UIKit sheet does: drag it down (once its content is scrolled to the top) and
 * let go past 30% of its height, or flick it down. A short pull springs back. `dismiss` slides it out and then calls
 * onClose, for the close button, a tap on the backdrop and Escape.
 */
export function useBottomSheet(onClose: () => void) {
  const panel = useRef<HTMLDivElement>(null)
  const layer = useRef<HTMLDivElement>(null)
  const closing = useRef(false)
  const offset = useRef(0)
  const close = useRef(onClose)
  close.current = onClose

  const slideOut = useCallback((velocity = 0) => {
    const sheet = panel.current
    if (closing.current) return
    closing.current = true
    if (!sheet || reducedMotion()) {
      close.current()
      return
    }
    const height = sheet.offsetHeight
    const ms = dismissDuration(height - offset.current, velocity)
    // The opening animation would override the transform while it runs.
    sheet.style.animation = 'none'
    sheet.style.transition = `transform ${ms}ms cubic-bezier(.3, .6, .5, 1)`
    sheet.style.transform = `translateY(${height}px)`
    if (layer.current) {
      layer.current.style.transition = `background-color ${ms}ms linear`
      layer.current.style.setProperty('--scrim', '0')
    }
    window.setTimeout(() => close.current(), ms)
  }, [])

  useEffect(() => {
    const sheet = panel.current
    if (!sheet) return
    let startY = 0, startX = 0, dragging = false, decided = false, samples: [number, number][] = []

    const setOffset = (value: number) => {
      offset.current = value
      sheet.style.transform = `translateY(${value}px)`
      // The backdrop (not the sheet inside it) fades as the sheet goes down.
      layer.current?.style.setProperty('--scrim', String(Math.max(0, 1 - Math.max(0, value) / sheet.offsetHeight)))
    }
    const start = (event: TouchEvent) => {
      if (closing.current || event.touches.length !== 1) return
      startY = event.touches[0].clientY
      startX = event.touches[0].clientX
      dragging = false
      decided = false
      samples = [[event.timeStamp, startY]]
    }
    const move = (event: TouchEvent) => {
      if (closing.current || event.touches.length !== 1) return
      const y = event.touches[0].clientY
      const dy = y - startY
      if (!decided) {
        const dx = event.touches[0].clientX - startX
        if (Math.abs(dy) < 6 && Math.abs(dx) < 6) return
        decided = true
        // Only a downward, mostly vertical drag with the content at its top moves the sheet; anything else scrolls.
        dragging = dy > 0 && Math.abs(dy) > Math.abs(dx) && sheet.scrollTop <= 0
        if (dragging) {
          startY = y
          sheet.style.animation = 'none'
          sheet.style.transition = 'none'
          if (layer.current) layer.current.style.transition = 'none'
        }
      }
      if (!dragging) return
      event.preventDefault()
      samples.push([event.timeStamp, y])
      if (samples.length > 12) samples.shift()
      setOffset(sheetOffset(y - startY))
    }
    const end = () => {
      if (!dragging) return
      dragging = false
      const velocity = releaseVelocity(samples)
      if (shouldDismiss(offset.current, velocity, sheet.offsetHeight)) {
        slideOut(velocity)
        return
      }
      sheet.style.transition = SETTLE
      if (layer.current) layer.current.style.transition = 'background-color .32s'
      setOffset(0)
    }
    sheet.addEventListener('touchstart', start, { passive: true })
    sheet.addEventListener('touchmove', move, { passive: false })
    sheet.addEventListener('touchend', end)
    sheet.addEventListener('touchcancel', end)
    return () => {
      sheet.removeEventListener('touchstart', start)
      sheet.removeEventListener('touchmove', move)
      sheet.removeEventListener('touchend', end)
      sheet.removeEventListener('touchcancel', end)
    }
  }, [slideOut])

  return { panel, layer, dismiss: slideOut }
}
