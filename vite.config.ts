import { defineConfig } from 'vitest/config';

export default defineConfig({
  // Caminhos relativos: o build funciona em https://<usuario>.github.io/<repo>/
  // sem precisar saber o nome do repositório.
  base: './',
  build: {
    chunkSizeWarningLimit: 800, // three.js sozinho passa de 500 kB
    // Página inicial (portfólio), uma página por fase (0 a 6b), a página de
    // conceitos (em português e inglês) e o benchmark.
    rollupOptions: {
      input: {
        main: 'index.html',
        fase0: 'fase0.html',
        fase1: 'fase1.html',
        fase2: 'fase2.html',
        fase3: 'fase3.html',
        fase4: 'fase4.html',
        fase5: 'fase5.html',
        fase6: 'fase6.html',
        fase6b: 'fase6b.html',
        conceitos: 'conceitos.html',
        conceitosEn: 'conceitos-en.html',
        benchmark: 'benchmark.html',
      },
    },
  },
  test: {
    include: ['tests/**/*.test.ts'],
    environment: 'node',
  },
});
