// Small SVG instruments shared by Home and Device: icons, arc gauges, segment meters, rings and line charts.

const PATHS = {
  home: 'M3 11l9-7 9 7v9a1 1 0 0 1-1 1h-5v-6H9v6H4a1 1 0 0 1-1-1z',
  device: 'M6 6h12a3 3 0 0 1 3 3v6a3 3 0 0 1-3 3H6a3 3 0 0 1-3-3V9a3 3 0 0 1 3-3zm6 3.5a2.5 2.5 0 1 0 0 5 2.5 2.5 0 0 0 0-5z',
  chip: 'M8 6h8a2 2 0 0 1 2 2v8a2 2 0 0 1-2 2H8a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2zM9 2v4M15 2v4M9 18v4M15 18v4M2 9h4M2 15h4M18 9h4M18 15h4',
  warn: 'M12 3l10 18H2zM12 10v5M12 18v.5',
  chev: 'M9 6l6 6-6 6',
  cam: 'M6 7h12a3 3 0 0 1 3 3v6a3 3 0 0 1-3 3H6a3 3 0 0 1-3-3v-6a3 3 0 0 1 3-3zM9 7l1.5-2h3L15 7M12 9.5a3.5 3.5 0 1 0 0 7 3.5 3.5 0 0 0 0-7z',
  power: 'M12 3v8M6.5 6.5a8 8 0 1 0 11 0',
  term: 'M5 8l4 4-4 4M12 17h7',
  car: 'M3 16v-3l2-5h9l3 4h3l1 2v2M5 17a2 2 0 1 0 4 0 2 2 0 0 0-4 0zM15 17a2 2 0 1 0 4 0 2 2 0 0 0-4 0z',
  level: 'M6 8h12a4 4 0 0 1 0 8H6a4 4 0 0 1 0-8zM12 10a2 2 0 1 0 0 4 2 2 0 0 0 0-4zM8 8v8M16 8v8',
  thermo: 'M14 14.8V5a2 2 0 0 0-4 0v9.8a4 4 0 1 0 4 0z',
  disk: 'M4 6c0-1.7 3.6-3 8-3s8 1.3 8 3-3.6 3-8 3-8-1.3-8-3zM4 6v12c0 1.7 3.6 3 8 3s8-1.3 8-3V6M4 12c0 1.7 3.6 3 8 3s8-1.3 8-3',
  restart: 'M20 12a8 8 0 1 1-2.3-5.7M20 4v5h-5',
  steer: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18zM12 9.5a2.5 2.5 0 1 0 0 5 2.5 2.5 0 0 0 0-5zM3.5 10h6M14.5 10h6M12 14.5V21',
  logs: 'M4 6h16M4 12h10M4 18h13',
  models: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 12l8-4.5M12 12v9M12 12L4 7.5',
  software: 'M12 3v12m-4-4 4 4 4-4M5 19h14',
  transfers: 'M7 4v14m-3-3 3 3 3-3M17 20V6m-3 3 3-3 3 3',
  live: 'M3 12h4l3-8 4 16 3-8h4',
  health: 'M3 12h4l2-5 4 10 2-5h6',
  wifi: 'M2 9a15 15 0 0 1 20 0M5 13a10 10 0 0 1 14 0M8.5 16.5a5 5 0 0 1 7 0M12 20h.01',
  bt: 'M7 7l10 10-5 4V3l5 4L7 17',
  close: 'M6 6l12 12M18 6 6 18',
  play: 'M8 5.5v13l10.5-6.5z',
  pin: 'M7 3h10v18l-5-4-5 4z',
  map: 'M3 6.5 9 4l6 2.5L21 4v13.5L15 20l-6-2.5L3 20zM9 4v13.5M15 6.5V20',
} as const
export type IconName = keyof typeof PATHS

export function Icon({ name, size = 20, color = 'currentColor', stroke = 2 }: { name: IconName; size?: number; color?: string; stroke?: number }) {
  return <svg className="gx-icon" width={size} height={size} viewBox="0 0 24 24" fill="none" stroke={color} strokeWidth={stroke}
              strokeLinecap="round" strokeLinejoin="round" aria-hidden="true"><path d={PATHS[name]} /></svg>
}

export const clamp = (value: number, low: number, high: number) => Math.min(high, Math.max(low, value))

function polar(cx: number, cy: number, r: number, degrees: number): [number, number] {
  const radians = (degrees - 90) * Math.PI / 180
  return [cx + r * Math.cos(radians), cy + r * Math.sin(radians)]
}

function arc(cx: number, cy: number, r: number, from: number, to: number) {
  const [x0, y0] = polar(cx, cy, r, from)
  const [x1, y1] = polar(cx, cy, r, to)
  return `M${x0.toFixed(2)} ${y0.toFixed(2)}A${r} ${r} 0 ${to - from > 180 ? 1 : 0} 1 ${x1.toFixed(2)} ${y1.toFixed(2)}`
}

/** A 240° arc gauge with a tick ring, for a temperature or a load. */
export function Gauge({ value, max, unit, color, label }: { value: number | null; max: number; unit: string; color: string; label: string }) {
  const start = -120, end = 120, cx = 70, cy = 62, r = 50
  const fraction = value === null ? 0 : clamp(value / max, 0, 1)
  const ticks = Array.from({ length: 13 }, (_, index) => {
    const angle = start + index * 20, major = index % 3 === 0
    const [x0, y0] = polar(cx, cy, r + 8, angle), [x1, y1] = polar(cx, cy, r + (major ? 14 : 11), angle)
    return <line key={index} x1={x0} y1={y0} x2={x1} y2={y1} stroke={`rgba(255,255,255,${major ? .3 : .14})`} strokeWidth={major ? 1.4 : 1} />
  })
  return <svg className="gx-gauge" viewBox="0 0 140 108" role="img" aria-label={`${label} ${value === null ? 'unknown' : `${Math.round(value)}${unit}`}`}>
    {ticks}
    <path d={arc(cx, cy, r, start, end)} fill="none" stroke="rgba(255,255,255,.08)" strokeWidth="7" strokeLinecap="round" />
    {value !== null && <path d={arc(cx, cy, r, start, start + (end - start) * Math.max(fraction, .01))} fill="none" stroke={color}
                             strokeWidth="7" strokeLinecap="round" />}
    <text x="70" y="66" textAnchor="middle" className="gx-gauge-value">{value === null ? '—' : Math.round(value)}
      <tspan className="gx-gauge-unit">{unit}</tspan></text>
    <text x="70" y="84" textAnchor="middle" className="gx-gauge-label">{label}</text>
  </svg>
}

/** An 18-segment bar meter, 0 to 100. */
export function Meter({ value, color = 'var(--accent)' }: { value: number | null; color?: string }) {
  const lit = value === null ? 0 : Math.round(clamp(value, 0, 100) / 100 * 18)
  return <div className="gx-meter" aria-hidden="true">
    {Array.from({ length: 18 }, (_, index) => <i key={index} style={index < lit ? { background: color } : undefined} />)}
  </div>
}

export function Ring({ percent, size = 38, color = 'var(--accent)' }: { percent: number | null; size?: number; color?: string }) {
  const r = size / 2 - 4, c = 2 * Math.PI * r, p = percent === null ? 0 : clamp(percent, 0, 100)
  return <svg width={size} height={size} viewBox={`0 0 ${size} ${size}`} aria-hidden="true">
    <circle cx={size / 2} cy={size / 2} r={r} fill="none" stroke="rgba(255,255,255,.1)" strokeWidth="4" />
    <circle cx={size / 2} cy={size / 2} r={r} fill="none" stroke={color} strokeWidth="4" strokeLinecap="round"
            strokeDasharray={`${(c * p / 100).toFixed(1)} ${c.toFixed(1)}`} transform={`rotate(-90 ${size / 2} ${size / 2})`} />
  </svg>
}

/** A line chart with a value scale on the left. `mark` draws a dashed limit line. */
export function LineChart({ series, low, high, unit, height = 64, mark }: {
  series: { values: number[]; color: string }[]; low: number; high: number; unit: string; height?: number; mark?: number
}) {
  const width = 320
  const y = (value: number) => height - clamp((value - low) / (high - low), 0, 1) * height
  const points = (values: number[]) => values.map((value, index) =>
    `${(values.length < 2 ? width : index / (values.length - 1) * width).toFixed(1)},${y(value).toFixed(1)}`).join(' ')
  return <div className="gx-chart">
    <div className="gx-chart-ticks" aria-hidden="true">
      {[high, (low + high) / 2, low].map(value => <span key={value}>{Math.round(value)}{unit}</span>)}
    </div>
    <svg viewBox={`0 0 ${width} ${height}`} preserveAspectRatio="none" width="100%" height={height} aria-hidden="true">
      {[.5, height / 2, height - .5].map(line => <path key={line} d={`M0 ${line}H${width}`} stroke="rgba(255,255,255,.07)" vectorEffect="non-scaling-stroke" />)}
      {mark !== undefined && <path d={`M0 ${y(mark).toFixed(1)}H${width}`} stroke="var(--rose)" strokeDasharray="5 4" opacity=".7"
                                   vectorEffect="non-scaling-stroke" />}
      {series.filter(line => line.values.length > 0).map((line, index) => <g key={index}>
        {index === 0 && line.values.length > 1 && <polygon points={`0,${height} ${points(line.values)} ${width},${height}`} fill={line.color} opacity=".08" />}
        <polyline points={points(line.values.length === 1 ? [line.values[0], line.values[0]] : line.values)} fill="none" stroke={line.color}
                  strokeWidth="2" strokeLinejoin="round" vectorEffect="non-scaling-stroke" />
      </g>)}
    </svg>
  </div>
}

export function duration(seconds: number | null) {
  if (seconds === null) return '—'
  const days = Math.floor(seconds / 86_400), hours = Math.floor(seconds % 86_400 / 3_600), minutes = Math.floor(seconds % 3_600 / 60)
  return days ? `${days}d ${hours}h` : hours ? `${hours}h ${minutes}m` : `${minutes}m`
}
