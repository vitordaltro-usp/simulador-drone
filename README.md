# Simulador de Drone Autônomo 3D

_[English version](README.en.md)_

Um quadricóptero autônomo simulado do zero, rodando inteiro no navegador: física 6-DOF, controle em cascata, A\* 3D, trajetória minimum snap, desvio de obstáculos móveis e navegação com LIDAR num mapa desconhecido. TypeScript, sem bibliotecas de robótica.

**[Abrir a demo](https://vitordaltro-usp.github.io/simulador-drone/)** · [Write-up técnico](docs/writeup.md) · [Por dentro do simulador](https://vitordaltro-usp.github.io/simulador-drone/conceitos.html) ([English](https://vitordaltro-usp.github.io/simulador-drone/conceitos-en.html)) · [Benchmark](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html) · [Vídeo de 1 minuto](https://vitordaltro-usp.github.io/simulador-drone/#video)

<p>
  <img src="docs/midia/fase4.gif" width="32%" alt="Fase 4: trajetória minimum snap pelo labirinto" />
  <img src="docs/midia/fase6.gif" width="32%" alt="Fase 6: LIDAR construindo o mapa de um labirinto desconhecido" />
  <img src="docs/midia/fase6b.gif" width="32%" alt="Fase extra: só a direção do destino, meta virtual contra o Bug de bússola" />
</p>

_Voo rápido pelo labirinto conhecido · mapa construído pelo LIDAR · só a direção do destino (verde) contra o Bug de bússola (vermelho)._

## Resultados

Benchmark com seeds fixas ([docs/resultados.md](docs/resultados.md), `npm run benchmark`):

- **175 de 175** voos autônomos chegaram sem colisão: mapa conhecido, obstáculos dinâmicos, mapa desconhecido com LIDAR e só a direção do destino, em 5 a 7 cenários cada, 10 seeds por cenário.
- **Degrau de 1 m:** 1,3% de sobressinal, acomodação em 1,7 s, erro em regime de milímetros.
- **Robustez:** com massa real de 80% a 120% da nominal e vento de até 4 m/s, o mesmo controlador (sem reajuste) completa o labirinto com 2 a 11 cm de erro RMS.
- **4 a 17 ms** por replanejamento (A\* 3D + minimum snap) em voo.

## As páginas

| Página                                                                                      | O que mostra                                                                                                                                         |
| ------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| [Início](https://vitordaltro-usp.github.io/simulador-drone/)                                | visão geral, vídeos de cada fase e arquitetura                                                                                                       |
| [Fase 1](https://vitordaltro-usp.github.io/simulador-drone/fase1.html)                      | drone planar 2D seguindo o mouse, sliders de ganho, Euler × RK4, telemetria                                                                          |
| [Fase 2](https://vitordaltro-usp.github.io/simulador-drone/fase2.html)                      | quadricóptero 3D: cascata posição → atitude (quatérnio) → taxa, missão de waypoints, pilotagem manual (ângulo e acro, teclado ou gamepad), vento     |
| [Fase 3](https://vitordaltro-usp.github.io/simulador-drone/fase3.html)                      | editor de voxels, A\* 3D com margem de segurança e linha de visada, voo até a chegada                                                                |
| [Fase 4](https://vitordaltro-usp.github.io/simulador-drone/fase4.html)                      | trajetória minimum snap nos limites físicos, feedforward por planicidade diferencial                                                                 |
| [Fase 5](https://vitordaltro-usp.github.io/simulador-drone/fase5.html)                      | pássaros e pessoas, sensor, rastreador α-β, replanejamento em voo e camada reativa                                                                   |
| [Fase 6](https://vitordaltro-usp.github.io/simulador-drone/fase6.html)                      | LIDAR 3D, mapa de ocupação com log-odds, mapa começando vazio                                                                                        |
| [Fase extra](https://vitordaltro-usp.github.io/simulador-drone/fase6b.html)                 | só a direção do destino: meta virtual e fronteiras × Bug de bússola                                                                                  |
| [Por dentro do simulador](https://vitordaltro-usp.github.io/simulador-drone/conceitos.html) | os conceitos, com interativos que rodam o código do núcleo (também [em inglês](https://vitordaltro-usp.github.io/simulador-drone/conceitos-en.html)) |
| [Benchmark](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html)               | as métricas acima, rodando ao vivo num Web Worker                                                                                                    |
| [Fase 0](https://vitordaltro-usp.github.io/simulador-drone/fase0.html)                      | hello world 3D com as convenções de eixos e motores                                                                                                  |

## Rodando

Requer Node 22 (ver `.nvmrc`).

```bash
npm install
npm run dev          # servidor de desenvolvimento em http://localhost:5173
npm test             # testes (Vitest)
npm run lint         # ESLint
npm run format       # Prettier
npm run check        # tudo acima + build, igual à CI
npm run benchmark    # benchmark completo (≈ 2 min), escreve docs/resultados.md
```

## Estrutura

```
src/
  core/        matemática própria: vetores, quatérnios, álgebra linear, RNG com seed
  physics/     dinâmica 6-DOF e planar, motores, integradores (Euler, RK4)
  control/     PID, cascata 2D e 3D, mixer X, modos manuais
  world/       grade de voxels, cenários, colisão, raycasting, agentes (pássaros e pessoas)
  perception/  sensor de alcance, rastreador α-β, LIDAR, mapa de ocupação, bússola
  planning/    A*, linha de visada, inflação, trajetória minimum snap, obstáculos dinâmicos, meta virtual, Bug, RRT*
  sim/         simuladores, seguidor de trajetória, navegador, episódios, benchmark e ensaios
  render/      Three.js (só visualização)
  ui/          páginas, painéis e gráficos
tests/         Vitest, um arquivo por módulo do núcleo
tools/         referência em Python (SciPy) e o benchmark de linha de comando
docs/          escopo, convenções, decisões, notas de cada fase, write-up e resultados
```

As pastas do núcleo (`core` a `sim`) não podem usar Three.js, DOM nem `Math.random`; o lint acusa erro. Por isso o mesmo código roda nas páginas, nos testes e no benchmark.

## Documentação

- [Write-up técnico](docs/writeup.md): o projeto inteiro em uma leitura
- [Resultados do benchmark](docs/resultados.md)
- [Convenções](docs/convencoes.md): unidades, ENU/FLU, quatérnios, numeração dos motores
- [Decisões](docs/decisoes.md): registro no formato ADR
- [Escopo e diário](docs/escopo.md)
- Notas de cada fase, com equações e experimentos: [1 (planar)](docs/fase1-modelo.md) · [2 (3D)](docs/fase2-modelo.md) · [3 (A\*)](docs/fase3-planejamento.md) · [4 (trajetória)](docs/fase4-trajetoria.md) · [5 (dinâmicos)](docs/fase5-dinamicos.md) · [6 (LIDAR)](docs/fase6-lidar.md) · [extra (direção)](docs/fase6b-direcao.md)

A solução de referência da física fica em `tools/referencia_quad.py` (Python + SciPy); o resultado salvo em `tests/fixtures/` é comparado com o simulador nos testes.

## Deploy

Cada push na `main` roda lint, formatação, testes e build, e publica `dist/` no GitHub Pages (`.github/workflows/deploy.yml`). No repositório, em **Settings → Pages**, a fonte precisa estar como **GitHub Actions**.
