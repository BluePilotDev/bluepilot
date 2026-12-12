import { Capacitor, registerPlugin } from '@capacitor/core'
import type { PluginListenerHandle } from '@capacitor/core'

export const Hotspot = registerPlugin<{
  prepare(): Promise<void>
  join(options: { ssid: string; password: string; address: string }): Promise<void>
  leave(options: { ssid: string }): Promise<void>
  bindCamera(options: { address: string }): Promise<void>
  getProof(options: { address: string; nonce: string; timeout: number }): Promise<{ status: number; data?: { proof?: string } }>
  download(options: { address: string; token: string; cacheName: string; readTimeout: number }): Promise<void>
  addListener(eventName: 'hotspotLost', listener: (event: { ssid: string }) => void): Promise<PluginListenerHandle>
}>('CompanionHotspot')

export const isAndroidHotspot = () => Capacitor.getPlatform() === 'android'

let androidMediaAddress: string | null = null

export function bindAndroidMedia(address: string) {
  androidMediaAddress = address
}

export function releaseAndroidMedia(address: string) {
  if (androidMediaAddress === address) androidMediaAddress = null
}

export function androidMediaFor(address: string) {
  return isAndroidHotspot() && androidMediaAddress === address ? Hotspot : null
}
