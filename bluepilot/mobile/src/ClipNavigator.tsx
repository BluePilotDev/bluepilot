import { Fragment } from 'react'
import './styles/routes.css'

export type NavigatorItem = { key: string; label: string; number: number; disabled?: boolean }

/** Previous and next buttons around a clip picker, with an optional strip showing which nearby clips exist. */
export function ClipNavigator({ items, value, gap, onSelect, previous, next, label = 'Clip', track = false, children }: {
  items: NavigatorItem[]; value: string | null; gap: boolean; onSelect: (key: string) => void
  previous?: string; next?: string; label?: string; track?: boolean; children?: React.ReactNode
}) {
  if (!items.length) return null
  const index = items.findIndex(item => item.key === value)
  const nearby = track && items.length > 1 ? items.slice(Math.max(0, index - 8), Math.max(0, index) + 9) : []
  return <div className="rd-clips" role="group" aria-label={`${label} navigation`}>
    <div className="rd-clip-bar">
      <button className="secondary compact rd-clip-arrow" type="button" aria-label={`Previous ${label.toLowerCase()}`}
              disabled={previous === undefined} onClick={() => previous !== undefined && onSelect(previous)}>‹</button>
      <label className="rd-clip-select"><span className="visually-hidden">{label}</span>
        <select value={gap || index < 0 ? '' : value ?? ''} onChange={event => onSelect(event.target.value)}>
          {(gap || index < 0) && <option value="" disabled>{gap ? 'Recording gap' : `Choose ${label.toLowerCase()}`}</option>}
          {items.map(item => <option key={item.key} value={item.key} disabled={item.disabled && item.key !== value}>{item.label}</option>)}
        </select>
      </label>
      <button className="secondary compact rd-clip-arrow" type="button" aria-label={`Next ${label.toLowerCase()}`}
              disabled={next === undefined} onClick={() => next !== undefined && onSelect(next)}>›</button>
    </div>
    {nearby.length > 1 && <div className="rd-clip-track" aria-label="Nearby clips">
      {nearby.map((item, position) => {
        const missing = position > 0 ? item.number - nearby[position - 1].number - 1 : 0
        const current = !gap && item.key === value
        return <Fragment key={item.key}>
          {missing > 0 && <span className="rd-clip-missing" style={{ flexGrow: Math.min(missing, 3) }}
                                title={`${missing} missing ${missing === 1 ? 'clip' : 'clips'}`} />}
          <button type="button" className={current ? 'current' : ''} disabled={item.disabled && !current}
                  aria-label={`Open ${item.label}`} aria-pressed={current} onClick={() => onSelect(item.key)} />
        </Fragment>
      })}
    </div>}
    {index >= 0 && items.length > 1 && <p className="rd-clip-position">{index + 1} of {items.length} available</p>}
    {children}
  </div>
}
