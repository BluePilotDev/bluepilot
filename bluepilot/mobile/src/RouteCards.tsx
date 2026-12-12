import { memo } from 'react'
import type { ReactNode } from 'react'
import type { DayGroup } from './routeFormat'
import { Icon, Meter } from './Instruments'
import './styles/routes.css'

export type BadgeTone = 'mint' | 'gold' | 'rose' | 'accent' | 'periwinkle' | 'neutral'
export type RouteBadge = { label: string; tone?: BadgeTone; title?: string }

export function Badges({ items }: { items: RouteBadge[] }) {
  if (!items.length) return null
  return <span className="rt-badges">
    {items.map(item => <span key={item.label} className={`rt-badge rt-tone-${item.tone ?? 'neutral'}`} title={item.title}>
      {item.label}
    </span>)}
  </span>
}

/** A stylized placeholder for drives without a picture, labeled with what the drive holds. */
export function ThumbnailPlaceholder({ label, kind = 'road' }: { label?: string; kind?: 'road' | 'log' | 'cloud' }) {
  return <span className={`rt-thumb-placeholder rt-thumb-${kind}`} aria-hidden="true">
    {label && <small>{label}</small>}
  </span>
}

export type RouteCardProps = {
  title: string; subtitle?: string; facts?: string[]; badges?: RouteBadge[]
  thumbnail: ReactNode; trailing?: ReactNode; disabled?: boolean; label?: string; onOpen: () => void
}

/** A drive with measured figures: a card with a playable thumbnail, figures and an engaged meter. */
export type DriveCardProps = {
  title: string; subtitle: string; duration?: string; thumbnail: ReactNode
  stats: [string, string][]; engaged?: number; pinned?: string; foot: { label: string; warn?: boolean }[]
  disabled?: boolean; onOpen: () => void
}

export const DriveRouteCard = memo(function DriveRouteCard({ title, subtitle, duration, thumbnail, stats, engaged, pinned, foot,
                                                             disabled, onOpen }: DriveCardProps) {
  return <button type="button" className="rt-card rc" disabled={disabled} onClick={onOpen}>
    <span className="rc-thumb">
      {thumbnail}
      {duration && <span className="rc-dur">{duration}</span>}
      <span className="rc-play"><Icon name="play" size={22} /></span>
    </span>
    <span className="rc-body">
      <span className="rc-top"><strong>{title}</strong>
        {pinned && <span className="rc-pin"><Icon name="pin" size={11} />{pinned}</span>}</span>
      <span className="rc-place">{subtitle}</span>
      {stats.length > 0 && <span className="rc-stats">
        {stats.map(([value, label]) => <span key={label}><b className="num">{value}</b><i>{label}</i></span>)}
      </span>}
      {engaged != null && <span className="rc-eng"><Meter value={engaged} />
        <span className="small"><b className="num accent">{Math.round(engaged)}%</b> engaged</span></span>}
      {foot.length > 0 && <span className="rc-foot">
        {foot.map(item => <span key={item.label} className={item.warn ? 'warn' : undefined}>
          {item.warn && <Icon name="warn" size={12} />}{item.label}</span>)}
      </span>}
    </span>
  </button>
})

export const RouteCard = memo(function RouteCard({ title, subtitle, facts = [], badges = [], thumbnail, trailing, disabled,
                                                   label, onOpen }: RouteCardProps) {
  return <button type="button" className="rt-card" disabled={disabled} onClick={onOpen} aria-label={label}>
    <span className="rt-card-thumb">{thumbnail}</span>
    <span className="rt-card-main">
      <strong className="rt-card-title">{title}</strong>
      {subtitle && <span className="rt-card-subtitle">{subtitle}</span>}
      {facts.length > 0 && <span className="rt-card-facts">{facts.map(fact => <span key={fact}>{fact}</span>)}</span>}
      <Badges items={badges} />
    </span>
    <span className="rt-card-end">{trailing}<span className="rt-chevron" aria-hidden="true">›</span></span>
  </button>
})

/** Cards grouped under day headings. Each source renders its own card for an item. */
export function RouteDayList<T>({ groups, label, render, itemKey }: {
  groups: DayGroup<T>[]; label: string; render: (item: T) => ReactNode; itemKey: (item: T) => string
}) {
  return <div className="rt-days" aria-label={label}>
    {groups.map(group => <section key={group.key} className="rt-day" aria-label={group.title}>
      <h3 className="rt-day-title">{group.title}<span>{group.items.length}</span></h3>
      <ul className="rt-card-list">
        {group.items.map(item => <li key={itemKey(item)}>{render(item)}</li>)}
      </ul>
    </section>)}
  </div>
}

export function RouteListLoading({ label }: { label: string }) {
  return <div className="rt-skeletons" role="status" aria-label={label}>
    {[0, 1, 2].map(index => <span key={index} className="rt-skeleton">
      <span /><span><i /><i /><i /></span>
    </span>)}
  </div>
}

export function RouteListEmpty({ title, children, action }: { title: string; children?: ReactNode; action?: ReactNode }) {
  return <div className="rt-empty">
    <ThumbnailPlaceholder kind="road" />
    <strong>{title}</strong>
    {children}
    {action}
  </div>
}

export function RouteListError({ message, onRetry, retryLabel = 'Retry' }: {
  message: string; onRetry?: () => void; retryLabel?: string
}) {
  return <div className="rt-error" role="alert">
    <p>{message}</p>
    {onRetry && <button className="secondary compact" type="button" onClick={onRetry}>{retryLabel}</button>}
  </div>
}

/** The heading block shared by the three route sources: title, optional action, and summary figures. */
export function RouteListHeader({ title, action, stats, children }: {
  title: string; action?: ReactNode; stats?: [string, ReactNode][]; children?: ReactNode
}) {
  return <div className="rt-list-header">
    <div className="rt-list-title"><h2>{title}</h2>{action}</div>
    {stats && stats.length > 0 && <dl className="rt-stats">
      {stats.map(([label, value]) => <div key={label}><dt>{label}</dt><dd>{value}</dd></div>)}
    </dl>}
    {children}
  </div>
}
