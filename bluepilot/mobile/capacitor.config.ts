import type { CapacitorConfig } from '@capacitor/cli'

const config: CapacitorConfig = {
  appId: 'dev.bluepilot.companion',
  appName: 'BluePilot Companion',
  webDir: 'dist',
  loggingBehavior: 'none',
  // Theme base (--bg in src/styles/glass.css), shown before the page paints.
  backgroundColor: '#020814',
  android: { allowMixedContent: true },
}

export default config
