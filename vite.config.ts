import { defineConfig } from 'vitest/config';

export default defineConfig({
  // MuJoCo ships its own .wasm next to the .js file, so it must not be pre-bundled.
  optimizeDeps: { exclude: ['@mujoco/mujoco'] },
  test: { testTimeout: 60_000 },
  build: { target: 'es2022', chunkSizeWarningLimit: 1200 },
});
