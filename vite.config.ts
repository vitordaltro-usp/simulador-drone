import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Caminhos relativos: o build funciona em https://<usuario>.github.io/<repo>/
  // sem precisar saber o nome do repositório.
  base: './',
  build: {
    chunkSizeWarningLimit: 800, // three.js sozinho passa de 500 kB
    // Uma página por fase: hello world 3D (0), drone planar (1) e quad 3D (2).
    rollupOptions: {
      input: {
        main: 'index.html',
        fase1: 'fase1.html',
        fase2: 'fase2.html',
      },
    },
  },
  test: {
    include: ['tests/**/*.test.ts'],
    environment: 'node',
  },
});
