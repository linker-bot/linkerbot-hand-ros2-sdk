import { defineConfig } from 'vite';

export default defineConfig({
  build: {
    outDir: '../linkerbot_hand_gui/resources/static', emptyOutDir: true,
    rollupOptions: { output: { manualChunks: { three: ['three', 'urdf-loader'] } } },
  },
  server: {
    proxy: {
      '/ws': { target: 'ws://127.0.0.1:7091', ws: true, rewriteWsOrigin: true },
      '/models': 'http://127.0.0.1:7091',
      '/api': 'http://127.0.0.1:7091',
      '/model-guide': 'http://127.0.0.1:7091',
    },
  },
});
