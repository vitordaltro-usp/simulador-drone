import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Caminhos relativos: o build funciona em https://<usuario>.github.io/<repo>/
  // sem precisar saber o nome do repositório.
  base: './',
  build: { chunkSizeWarningLimit: 800 }, // three.js sozinho passa de 500 kB
  test: {
    include: ['tests/**/*.test.ts'],
    environment: 'node',
  },
});
