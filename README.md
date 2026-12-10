# Simulador de Drone Autônomo 3D

Simulador de quadricóptero autônomo que roda inteiro no navegador: física 6-DOF, controle em cascata, planejamento de caminho e desvio de obstáculos. Escopo completo em [docs/escopo.md](docs/escopo.md).

**Status:** Fase 6 (LIDAR e mapa desconhecido). Páginas:

- [`fase2.html`](https://vitordaltro-usp.github.io/simulador-drone/fase2.html): quadricóptero 3D com controle em cascata, missão de waypoints, pilotagem manual (ângulo e acro, teclado ou gamepad), três câmeras e telemetria
- [`fase3.html`](https://vitordaltro-usp.github.io/simulador-drone/fase3.html): editor de mapa de voxels, A* 3D com margem de segurança e simplificação do caminho, voo autônomo até a chegada e detecção de colisão
- [`fase5.html`](https://vitordaltro-usp.github.io/simulador-drone/fase5.html): pássaros e pessoas se movendo, sensor de alcance, previsão por velocidade constante, replanejamento em voo e camada reativa; "gerar surpresa", três níveis e benchmark por seed
- [`fase6.html`](https://vitordaltro-usp.github.io/simulador-drone/fase6.html): o drone começa sem mapa e atravessa o cenário com um LIDAR simulado; nuvem de pontos, mapa de ocupação (log-odds) sobre o mundo verdadeiro, presets de sensor e benchmark
- [`fase6b.html`](https://vitordaltro-usp.github.io/simulador-drone/fase6b.html): fase extra; o drone só sabe a direção do destino (bússola) e descobre o mapa com o LIDAR; meta virtual e fronteiras × Bug de bússola, voando juntos
- [`conceitos.html`](https://vitordaltro-usp.github.io/simulador-drone/conceitos.html): **por dentro do simulador**: matemática (quatérnios), física, controle (PID, cascata), mundo (voxels, raycasting), percepção (LIDAR, log-odds, filtro α-β), planejamento (A*, RRT*, minimum snap), simulação (passo fixo) e render (Three.js), com interativos que rodam o código do núcleo; versão em inglês em [`conceitos-en.html`](https://vitordaltro-usp.github.io/simulador-drone/conceitos-en.html)
- [`fase4.html`](https://vitordaltro-usp.github.io/simulador-drone/fase4.html): trajetória minimum snap pelos waypoints do A*, nos limites físicos (velocidade, aceleração, empuxo, inclinação), com feedforward por planicidade diferencial; compara com o voo parando da Fase 3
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
- [Fase 2: modelo e controle 3D](docs/fase2-modelo.md): 6-DOF, mixer, cascata, validação e experimentos
- [Fase 3: mapa e planejamento](docs/fase3-planejamento.md): voxels, inflação, A* passo a passo, linha de visada e experimentos
- [Fase 4: trajetória suave](docs/fase4-trajetoria.md): minimum snap como sistema linear, alocação de tempo, correção de colisão e feedforward
- [Fase 5: obstáculos dinâmicos](docs/fase5-dinamicos.md): agentes com seed, sensor e rastreador α-β, conflito no tempo, replanejamento em voo, camada reativa, benchmark e falhas
- [Fase 6: LIDAR e ambiente desconhecido](docs/fase6-lidar.md): raycasting, log-odds e modelo inverso do sensor, planejamento otimista, regra do "já visto", benchmark por sensor
- [Fase extra: só a direção do destino](docs/fase6b-direcao.md): bússola e marcador, meta virtual na direção, fronteiras, compromisso, Bug de bússola e benchmark lado a lado

A solução de referência da física (seção 9 do escopo) fica em `tools/referencia_quad.py` (Python + SciPy); o resultado salvo em `tests/fixtures/` é comparado com o simulador nos testes.

## Deploy

Cada push na `main` roda lint, formatação, testes e build, e publica `dist/` no GitHub Pages (`.github/workflows/deploy.yml`). No repositório, em **Settings → Pages**, a fonte precisa estar como **GitHub Actions**.
