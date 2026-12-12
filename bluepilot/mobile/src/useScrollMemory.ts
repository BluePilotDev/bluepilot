import { useCallback, useEffect, useRef } from 'react'
import type { RefObject } from 'react'

/** The element that scrolls this content: a scrolling ancestor when the app shell is fixed, otherwise the page. */
export function scrollParent(element: Element | null): Element {
  for (let node = element?.parentElement ?? null; node; node = node.parentElement) {
    const { overflowY } = getComputedStyle(node)
    if ((overflowY === 'auto' || overflowY === 'scroll') && node.scrollHeight > node.clientHeight) return node
  }
  return document.scrollingElement ?? document.documentElement
}

/**
 * Keeps a list's scroll position while one of its items is open in place of the list. Call the returned function
 * just before opening an item. Opening scrolls to the top; closing returns to the remembered position.
 */
export function useScrollMemory(anchor: RefObject<HTMLElement | null>, detail: boolean, active: boolean) {
  const saved = useRef<{ container: Element; top: number } | null>(null)
  const previous = useRef(detail)

  const remember = useCallback(() => {
    const container = scrollParent(anchor.current)
    saved.current = { container, top: container.scrollTop }
  }, [anchor])

  useEffect(() => {
    const changed = previous.current !== detail
    previous.current = detail
    if (!active || !changed) return
    const frame = requestAnimationFrame(() => {
      const container = scrollParent(anchor.current)
      const top = detail ? 0 : saved.current?.container === container ? saved.current.top : 0
      container.scrollTo({ top })
    })
    return () => cancelAnimationFrame(frame)
  }, [active, anchor, detail])

  return remember
}
