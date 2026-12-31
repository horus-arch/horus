/**
 * @file vite.config.ts
 * @brief How the page is built and served while it is developed.
 */

import { defineConfig } from 'vite';
import vue from '@vitejs/plugin-vue';

export default defineConfig({
  plugins: [vue()],
  base: './' /* the built page works from any folder of a web server */,
  build: { outDir: process.env.HORUS_WEB_OUT ?? 'dist', emptyOutDir: true },
  test: { include: ['test/unit/**/*.test.ts'] },
});
