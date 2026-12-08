import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Caminhos relativos: o build funciona em https://<usuario>.github.io/<repo>/
  // sem precisar saber o nome do repositório.
  base: './',
  build: {
    chunkSizeWarningLimit: 800, // three.js sozinho passa de 500 kB
    // Duas páginas: o hello world 3D (Fase 0) e o drone planar (Fase 1).
    rollupOptions: {
      input: {
        main: 'index.html',
        fase1: 'fase1.html',
      },
    },
  },
  test: {
    include: ['tests/**/*.test.ts'],
    environment: 'node',
  },
});
