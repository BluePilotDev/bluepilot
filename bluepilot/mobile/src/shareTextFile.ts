import { Capacitor } from '@capacitor/core'
import { Directory, Encoding, Filesystem } from '@capacitor/filesystem'
import { Share } from '@capacitor/share'

export async function shareTextFile(filename: string, text: string, mimeType: string, title: string) {
  if (Capacitor.isNativePlatform()) {
    const file = await Filesystem.writeFile({ path: filename, directory: Directory.Cache, data: text, encoding: Encoding.UTF8 })
    try {
      await Share.share({ files: [file.uri], dialogTitle: title })
    } catch (error) {
      if (error instanceof Error && error.message === 'Share canceled') return false
      throw error
    }
    return true
  }

  const url = URL.createObjectURL(new Blob([text], { type: mimeType }))
  const link = document.createElement('a')
  link.href = url
  link.download = filename
  document.body.append(link)
  link.click()
  link.remove()
  setTimeout(() => URL.revokeObjectURL(url), 1_000)
  return true
}
