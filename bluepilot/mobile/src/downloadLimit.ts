const KEY = 'companion-download-limit-v1'
export const DOWNLOAD_LIMITS = [250_000_000, 500_000_000, 1_000_000_000, 2_000_000_000, 5_000_000_000, 10_000_000_000]

export function downloadLimit(demo = false) {
  try {
    const value = Number((demo ? sessionStorage : localStorage).getItem(KEY))
    return DOWNLOAD_LIMITS.includes(value) ? value : null
  } catch {
    return null
  }
}

export function setDownloadLimit(value: number | null, demo: boolean) {
  const storage = demo ? sessionStorage : localStorage
  if (value === null) storage.removeItem(KEY)
  else if (DOWNLOAD_LIMITS.includes(value)) storage.setItem(KEY, String(value))
  else throw new Error('Invalid download limit.')
}
