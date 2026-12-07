// @ts-check
import js from '@eslint/js';
import tseslint from 'typescript-eslint';
import prettier from 'eslint-config-prettier';
import globals from 'globals';

// Camadas do núcleo: TypeScript puro, sem Three.js e sem DOM (ver docs/convencoes.md).
const NUCLEO = [
  'src/core/**',
  'src/physics/**',
  'src/control/**',
  'src/planning/**',
  'src/perception/**',
  'src/world/**',
  'src/sim/**',
];

export default tseslint.config(
  { ignores: ['dist/', 'node_modules/', 'coverage/'] },
  js.configs.recommended,
  ...tseslint.configs.recommended,
  {
    languageOptions: { globals: { ...globals.browser } },
  },
  {
    files: NUCLEO,
    languageOptions: { globals: { ...globals.es2022 } },
    rules: {
      'no-restricted-imports': [
        'error',
        {
          patterns: [
            { group: ['three', 'three/*'], message: 'O núcleo não pode depender do Three.js.' },
            {
              group: ['**/render/**', '**/ui/**'],
              message: 'O núcleo não pode importar render/ui.',
            },
          ],
        },
      ],
      'no-restricted-globals': [
        'error',
        { name: 'window', message: 'O núcleo não pode usar o DOM.' },
        { name: 'document', message: 'O núcleo não pode usar o DOM.' },
        {
          name: 'requestAnimationFrame',
          message: 'O laço de tempo fica em sim/ com relógio próprio.',
        },
      ],
      'no-restricted-properties': [
        'error',
        { object: 'Math', property: 'random', message: 'Use o RNG com seed (determinismo).' },
      ],
    },
  },
  prettier,
);
