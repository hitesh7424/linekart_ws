import { defineConfig } from 'vite'
import { fileURLToPath } from 'node:url'
import { descriptionPlugin } from './description.mjs'

export default defineConfig({
  base: './',
  plugins: [descriptionPlugin()],
  server: { fs: { allow: [fileURLToPath(new URL('..', import.meta.url))] } },
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
})
