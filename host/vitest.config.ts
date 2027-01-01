import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vitest/config';

const rootDir = path.dirname(fileURLToPath(import.meta.url));

export default defineConfig({
  resolve: {
    alias: {
      '@luma/contracts': path.join(rootDir, 'packages/contracts/src/index.ts'),
      '@luma/memory-engine': path.join(rootDir, 'packages/memory-engine/src/index.ts'),
      '@luma/orch-bridge': path.join(rootDir, 'packages/orch-bridge/src/index.ts'),
      '@luma/voice-hub': path.join(rootDir, 'packages/voice-hub/src/index.ts'),
      '@luma/luma-client': path.join(rootDir, 'packages/luma-client/src/index.ts'),
      '@luma/flight-recorder': path.join(rootDir, 'packages/flight-recorder/src/index.ts'),
      '@luma/host': path.join(rootDir, 'apps/luma-host/src/index.ts'),
      '@luma/stage-console': path.join(rootDir, 'apps/stage-console/src/index.ts'),
    },
  },
  server: {
    deps: {
      external: ['@eclipse-zenoh/zenoh-ts'],
    },
  },
  test: {
    environment: 'node',
    include: ['packages/*/src/__tests__/**/*.test.ts', 'apps/*/src/__tests__/**/*.test.ts'],
    testTimeout: 15000,
    hookTimeout: 15000,
  },
});
