import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Caminhos relativos: o build funciona em https://<usuario>.github.io/<repo>/
  // sem precisar saber o nome do repositório.
  base: './',
  build: {
    chunkSizeWarningLimit: 800, // three.js sozinho passa de 500 kB
    // Uma página por fase: hello world 3D (0), drone planar (1), quad 3D (2) e mapa + A* (3) trajetória suave (4), obstáculos dinâmicos (5) e LIDAR (6).
    rollupOptions: {
      input: {
        main: 'index.html',
        fase1: 'fase1.html',
        fase2: 'fase2.html',
        fase3: 'fase3.html',
        fase4: 'fase4.html',
        fase5: 'fase5.html',
        fase6: 'fase6.html',
      },
    },
  },
  test: {
    include: ['tests/**/*.test.ts'],
    environment: 'node',
  },
});
