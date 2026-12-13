import { defineConfig } from 'vite'
import { descriptionPlugin } from './description.mjs'

export default defineConfig({
  base: './',
  plugins: [descriptionPlugin()],
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
})
