# Simulador de Drone Autônomo 3D

Simulador de quadricóptero autônomo que roda inteiro no navegador: física 6-DOF, controle em cascata, planejamento de caminho e desvio de obstáculos. Escopo completo em [docs/escopo.md](docs/escopo.md).

**Status:** Fase 1 (quadricóptero planar 2D). Páginas:

- [`fase1.html`](https://vitordaltro-usp.github.io/simulador-drone/fase1.html): drone planar seguindo o mouse, com sliders de ganhos e telemetria ao vivo
- [`index.html`](https://vitordaltro-usp.github.io/simulador-drone/): hello world 3D da Fase 0, com as convenções de eixos e motores

## Rodando

Requer Node 22 (ver `.nvmrc`).

```bash
npm install
npm run dev        # servidor de desenvolvimento em http://localhost:5173
npm test           # testes (Vitest)
npm run lint       # ESLint
npm run format     # Prettier
npm run check      # tudo acima + build, igual à CI
```

## Estrutura

```
src/
  core/        matemática: vetores, quatérnios, matrizes
  physics/     dinâmica, motores, integrador, colisões
  control/     controladores e mixer
  planning/    grade de voxels, A*, RRT*, trajetórias
  perception/  sensores, occupancy grid
  world/       mundo, obstáculos dinâmicos, cenários
  sim/         laço de simulação, relógio, RNG
  render/      Three.js (só visualização)
  ui/          editor, painéis, telemetria
tests/
scenarios/     mapas e cenários em JSON
docs/          escopo, convenções, decisões
```

As pastas do núcleo (`core` a `sim`) não podem usar Three.js, DOM nem `Math.random`; o lint acusa erro.

## Documentação

- [Convenções](docs/convencoes.md): unidades, ENU/FLU, quatérnios, numeração dos motores
- [Decisões](docs/decisoes.md): registro no formato ADR
- [Fase 1: modelo e controle](docs/fase1-modelo.md): equações, ganhos e experimentos

## Deploy

Cada push na `main` roda lint, formatação, testes e build, e publica `dist/` no GitHub Pages (`.github/workflows/deploy.yml`). No repositório, em **Settings → Pages**, a fonte precisa estar como **GitHub Actions**.
