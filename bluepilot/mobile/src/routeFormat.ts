// Shared labels for drive lists and drive details, so every route source reads the same way.

const DAY_MS = 86_400_000

export type DayGroup<T> = { key: string; title: string; items: T[] }

function dayKey(time: Date) {
  return `${time.getFullYear()}-${time.getMonth() + 1}-${time.getDate()}`
}

/** Groups items in their existing order under local calendar days. Items without a time go last. */
export function groupByDay<T>(items: T[], timeOf: (item: T) => number | null, now = Date.now(),
                              locale?: string): DayGroup<T>[] {
  const today = new Date(now)
  const yesterday = new Date(now - DAY_MS)
  const named = new Intl.DateTimeFormat(locale, { weekday: 'long', month: 'long', day: 'numeric' })
  const dated = new Intl.DateTimeFormat(locale, { weekday: 'long', month: 'long', day: 'numeric', year: 'numeric' })
  const groups = new Map<string, DayGroup<T>>()
  const undated: T[] = []
  for (const item of items) {
    const time = timeOf(item)
    if (time === null || !Number.isFinite(time)) {
      undated.push(item)
      continue
    }
    const date = new Date(time)
    const key = dayKey(date)
    let group = groups.get(key)
    if (!group) {
      const title = key === dayKey(today) ? 'Today' : key === dayKey(yesterday) ? 'Yesterday' :
        (date.getFullYear() === today.getFullYear() ? named : dated).format(date)
      group = { key, title, items: [] }
      groups.set(key, group)
    }
    group.items.push(item)
  }
  const result = [...groups.values()]
  if (undated.length) result.push({ key: 'undated', title: 'Date unavailable', items: undated })
  return result
}

/** "8:14 – 8:52 AM" when the end is known, otherwise the start time. */
export function timeRange(start: number, end?: number, locale?: string) {
  const format = new Intl.DateTimeFormat(locale, { hour: 'numeric', minute: '2-digit' })
  return end !== undefined && end > start ? format.formatRange(start, end) : format.format(start)
}

/** A compact duration: 45 s, 12 min, 1 h 05 min. Narrow places, such as a stat column, use 45s, 12m, 1h 05m. */
export function durationLabel(seconds: number, narrow = false) {
  if (!Number.isFinite(seconds) || seconds <= 0) return ''
  if (seconds < 60) return narrow ? `${Math.round(seconds)}s` : `${Math.round(seconds)} s`
  const minutes = Math.round(seconds / 60)
  if (minutes < 60) return narrow ? `${minutes}m` : `${minutes} min`
  const [hours, rest] = [Math.floor(minutes / 60), String(minutes % 60).padStart(2, '0')]
  return narrow ? `${hours}h ${rest}m` : `${hours} h ${rest} min`
}

export function plural(count: number, one: string, many = `${one}s`) {
  return `${count} ${count === 1 ? one : many}`
}

export function parseTime(value: string) {
  const time = Date.parse(value)
  return Number.isFinite(time) ? time : null
}
