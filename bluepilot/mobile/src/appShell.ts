export const APP_CONTENT_ID = 'app-content'

// The window never scrolls: the shell keeps its header and tab bar fixed and scrolls only this element.
export function appScroller(): HTMLElement {
  return document.getElementById(APP_CONTENT_ID) ?? document.documentElement
}
