import type { ClipPreview } from './downloads.ts'

const CLIP_LIMIT = 4
const BYTE_LIMIT = 24 * 1024 * 1024

export class ClipPreviewCache {
  private files = new Map<string, ClipPreview>()
  private bytes = 0

  get(key: string) {
    return this.files.get(key) ?? null
  }

  touch(key: string) {
    const file = this.files.get(key)
    if (file) {
      this.files.delete(key)
      this.files.set(key, file)
    }
  }

  add(key: string, file: ClipPreview) {
    this.remove(key)
    this.files.set(key, file)
    this.bytes += file.bytes
    while (this.files.size > CLIP_LIMIT || this.bytes > BYTE_LIMIT) {
      const oldest = this.files.keys().next().value
      if (oldest === undefined) break
      this.remove(oldest)
    }
  }

  preload(currentKey: string, key: string, file: ClipPreview) {
    const currentBytes = this.get(currentKey)?.bytes ?? 0
    if (currentBytes + file.bytes > BYTE_LIMIT) {
      void file.release()
      return
    }
    this.touch(currentKey)
    this.add(key, file)
  }

  remove(key: string) {
    const file = this.files.get(key)
    if (!file) return
    this.files.delete(key)
    this.bytes -= file.bytes
    void file.release()
  }

  clear() {
    for (const key of this.files.keys()) this.remove(key)
  }
}
