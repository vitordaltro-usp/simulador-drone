# Simulador de Drone Autônomo 3D no Navegador

> Documento vivo de escopo do projeto. Atualizar ao fim de cada etapa: marcar o que foi feito, registrar decisões e anotar o que mudou.

**Início:** dezembro/2026 · **Horizonte:** férias até a volta às aulas (~10 semanas + folga)
**Formato:** projeto pessoal, construído etapa por etapa com o Claude

---

## 1. Visão geral

Um simulador 3D, rodando inteiramente no navegador, de um quadricóptero autônomo. O usuário monta um mapa (obstáculos em voxels), define um ponto de largada e um de chegada, e o drone:

1. planeja um caminho livre de colisões;
2. gera uma trajetória suave que ele consegue voar fisicamente;
3. segue essa trajetória com um controlador realista;
4. reage a obstáculos inesperados (pássaros, pessoas) que aparecem durante o voo;
5. _(bônus)_ percebe o ambiente com um LIDAR simulado e navega por um mapa inicialmente desconhecido.

A referência estética e de desempenho são os drones pequenos e rápidos de FPV, mas aqui **voando sozinhos**.

### Objetivos de aprendizado

- Dinâmica de corpo rígido 3D, rotações e quatérnios
- Controle em cascata e ajuste de controladores
- Planejamento de caminho e geração de trajetória
- Percepção e mapeamento (bônus)
- Engenharia de software de um sistema de tempo real com várias camadas

### Entregáveis finais

- [x] Repositório no GitHub, organizado e com testes
- [x] Demo pública no navegador (GitHub Pages ou Vercel)
- [x] README com GIFs/vídeos e instruções
- [x] Write-up técnico curto (modelagem, controle, planejamento, resultados) para portfólio/LinkedIn (`docs/writeup.md`)

---

## 2. Escopo

### Dentro do escopo (MVP)

- Física 6-DOF do quadricóptero com modelo de rotores
- Controlador em cascata (posição → atitude → velocidade angular → motores)
- Visualização 3D em tempo real
- Editor de mapa em voxels, com salvar/carregar (JSON)
- Planejamento global (A*) num mapa conhecido + trajetória suave
- Painel de telemetria e ajuste de parâmetros ao vivo
- Modo de pilotagem manual pelo teclado/gamepad (valida o controle e é divertido)

### Extensões (prováveis)

- Obstáculos dinâmicos com detecção e desvio
- Trajetórias agressivas (minimum snap / minimum jerk)
- Vento e perturbações
- Modo benchmark com métricas automáticas

### Bônus (se der tempo)

- LIDAR simulado + mapeamento por occupancy grid
- Exploração de ambiente desconhecido
- Ruído de sensores + estimador de estado (filtro complementar ou EKF)
- Múltiplos drones

### Fora do escopo

- Hardware físico (o braço robótico fica para um projeto posterior)
- Aerodinâmica detalhada (CFD, efeito solo, interação entre rotores)
- Visão computacional com câmera
- Integração com PX4/ROS (fica só como referência de arquitetura)

---

## 3. Arquitetura

### Princípio central: mundo real × mapa do drone

O simulador mantém duas representações separadas:

|                | **Mundo (verdade)**                     | **Mapa do drone (crença)**    |
| -------------- | --------------------------------------- | ----------------------------- |
| O que é        | O que realmente existe na simulação     | O que o drone acha que existe |
| Quem usa       | Física, colisões, sensores              | Planejador, desvio            |
| Atualizado por | Editor do usuário, obstáculos dinâmicos | Mapa inicial + sensores       |

Com isso os dois cenários imaginados viram **o mesmo código com condições iniciais diferentes**:

- **Mapa conhecido + surpresas:** a crença começa igual ao mundo; obstáculos dinâmicos só entram na crença quando detectados.
- **Ambiente desconhecido + LIDAR:** a crença começa vazia e vai sendo preenchida pelo sensor.

> Regra de ouro: **o planejador nunca lê o mundo diretamente**, só a crença. Se ler, o drone "trapaceia".

### Camadas

```
┌──────────────────────────────────────────────────────────┐
│  UI: editor de mapa, painéis, telemetria, controles      │
├──────────────────────────────────────────────────────────┤
│  Visualização (Three.js) — só lê o estado, nunca altera  │
├──────────────────────────────────────────────────────────┤
│  Autonomia                                               │
│   Planejador global (A*/RRT*) → caminho                  │
│   Gerador de trajetória → referência suave p(t)          │
│   Desvio local → ajusta referência perto de obstáculos   │
├──────────────────────────────────────────────────────────┤
│  Percepção: sensores simulados → atualiza mapa de crença │
├──────────────────────────────────────────────────────────┤
│  Controle: posição → atitude → taxa angular → mixer      │
├──────────────────────────────────────────────────────────┤
│  Física: dinâmica 6-DOF, motores, integrador, colisões   │
└──────────────────────────────────────────────────────────┘
```

### Laço de simulação

- **Passo de física fixo** (ex.: 500 Hz–1 kHz), desacoplado da taxa de renderização (~60 Hz). Ver "Fix Your Timestep!" nas referências.
- Taxas típicas por camada (inspiradas no PX4):
  - Controle de taxa angular: igual à física (~500 Hz–1 kHz)
  - Controle de atitude: ~250 Hz
  - Controle de posição: ~50–100 Hz
  - Planejamento/replanejamento: ~1–10 Hz (num Web Worker se ficar pesado)
- **Núcleo de simulação independente do navegador:** física, controle e planejamento em TypeScript puro, sem dependência de Three.js ou DOM. Isso permite testes automatizados, execução "headless" e simulação mais rápida que o tempo real.
- **Determinismo:** gerador de números aleatórios com _seed_, para que todo cenário (inclusive pássaros aleatórios) seja reproduzível.

### Estrutura de pastas sugerida

```
src/
  core/         # matemática: vetores, quatérnios, matrizes
  physics/      # dinâmica, motores, integrador, colisões
  control/      # controladores e mixer
  planning/     # grade de voxels, A*, RRT*, trajetórias
  perception/   # sensores, occupancy grid
  world/        # mundo, obstáculos dinâmicos, cenários
  sim/          # laço de simulação, relógio, RNG
  render/       # Three.js (só visualização)
  ui/           # editor, painéis, telemetria
tests/
scenarios/      # mapas e cenários salvos em JSON
docs/           # este documento, notas de modelagem, decisões
```

---

## 4. Convenções (definir no início e não mudar)

- **Unidades:** SI em todo o núcleo (m, s, kg, rad, N). Graus só na interface.
- **Referencial do mundo:** ENU (x leste, y norte, **z para cima**).
- **Referencial do corpo:** FLU (x frente, y esquerda, z para cima).
- **Atenção:** o Three.js usa **y para cima**. A conversão de eixos acontece **só** na camada de renderização.
- **Quatérnios:** convenção de Hamilton, ordem `(w, x, y, z)`, representando a rotação corpo → mundo. Normalizar após cada passo de integração.
- **Numeração dos motores e sentido de rotação:** fixar em um diagrama em `docs/` (configuração em X).
- **Nomes:** sufixos explícitos de referencial quando houver ambiguidade (`vel_W`, `omega_B`).

> Erros de convenção de eixos e de quatérnio são a causa nº 1 de bugs em simuladores de drone. Vale gastar uma hora documentando isso bem.

---

## 5. Roteiro de desenvolvimento

Cada fase termina com algo **funcionando e demonstrável**. Os critérios de conclusão servem para saber quando parar de polir e seguir em frente.

### Fase 0 — Setup e fundamentos (≈ 3–4 dias)

- [x] Repositório, Vite + TypeScript, lint/format, testes, deploy automático ([repo](https://github.com/vitordaltro-usp/simulador-drone) · [demo](https://vitordaltro-usp.github.io/simulador-drone/))
- [ ] Estudo: rotações, matrizes de rotação, ângulos de Euler, quatérnios
- [ ] Estudo: aulas iniciais do curso _Aerial Robotics_ (dinâmica do quadricóptero)
- [x] Decidir convenções (seção 4) e registrar (`docs/convencoes.md`; motores PX4 Quad X e D11 confirmados em 08/12)
- **Pronto quando:** página de "hello world" publicada e convenções documentadas.

### Fase 1 — Quadricóptero planar 2D (≈ 1,5–2 semanas)

Mesmos conceitos do 3D, com 3 graus de liberdade (y, z, θ) e dois "rotores".

- [x] Modelo dinâmico 2D + integrador (Euler semi-implícito e RK4, para comparar)
- [x] Controlador em cascata: posição → ângulo → empuxo/torque
- [x] Saturação dos motores e _anti-windup_
- [x] Visualização em Canvas 2D, com o drone seguindo o mouse
- [x] Sliders de ganhos e gráficos de telemetria ao vivo ([PR #1](https://github.com/vitordaltro-usp/simulador-drone/pull/1), mergeado)
- **Pronto quando:** o drone segue o cursor de forma estável, você consegue explicar o efeito de cada ganho e já viu o sistema ficar instável de propósito.

### Fase 2 — Dinâmica e controle 3D (≈ 2 semanas)

- [x] Biblioteca de matemática própria (`src/core`, D2) ([PR #3](https://github.com/vitordaltro-usp/simulador-drone/pull/3), mergeado)
- [x] Dinâmica 6-DOF com quatérnios, modelo de motores (atraso de 1ª ordem) e arrasto
- [x] Mixer para configuração em X
- [x] Controle em cascata completo: posição → atitude → taxa angular (D4: erro por quatérnio)
- [x] Cena Three.js: drone, chão, câmeras (seguir, livre, FPV)
- [x] Modo manual (teclado/gamepad) nos modos "angle" e "acro"
- [x] Testes: hover com empuxo = m·g, conservação na ausência de forças, comparação com solução de referência (SciPy, `tools/referencia_quad.py`)
- **Pronto quando:** decola, faz hover, voa entre waypoints e você consegue pilotar manualmente.

### Fase 3 — Mapa e navegação autônoma (≈ 1,5 semana)

- [x] Grade de voxels (mundo) e editor: adicionar/remover blocos, largada e chegada ([PR #6](https://github.com/vitordaltro-usp/simulador-drone/pull/6), mergeado)
- [x] Salvar/carregar cenários em JSON + alguns cenários prontos (5: labirinto, parede, janela, floresta, vazio)
- [x] Inflação de obstáculos (espaço de configuração com margem de segurança)
- [x] A* 3D (26-vizinhos) e simplificação do caminho (line-of-sight)
- [x] Seguimento do caminho com o controlador da Fase 2
- [x] Detecção de colisão drone × voxels
- **Pronto quando:** você desenha um labirinto, clica em "voar" e o drone chega sozinho sem bater.

### Fase 4 — Trajetórias suaves e voo rápido (≈ 1 semana)

- [x] Geração de trajetória polinomial (minimum jerk/snap) passando pelos waypoints
- [x] Alocação de tempo entre segmentos e verificação de limites (velocidade, empuxo)
- [x] Controle com _feedforward_ de aceleração (planicidade diferencial)
- [x] Verificação de colisão da trajetória e correção
- **Pronto quando:** o drone faz o percurso rápido e suave, "no estilo FPV", sem violar limites físicos.

### Fase 5 — Obstáculos dinâmicos (≈ 1,5–2 semanas)

- [x] Agentes: pássaros (3D, movimento aleatório ou _boids_) e pessoas (no chão)
- [x] Sensor simples de detecção por alcance (antes do LIDAR)
- [x] Previsão simples do movimento dos obstáculos (velocidade constante)
- [x] Estratégia de desvio (ver decisões): replanejamento rápido + desvio reativo local
- [x] Botão "gerar surpresa" e níveis de dificuldade
- **Pronto quando:** em cenários com obstáculos aleatórios, o drone chega ao destino na grande maioria das execuções, e as falhas são entendidas.

### Fase 6 — Bônus: LIDAR e ambiente desconhecido (≈ 1,5 semana)

- [x] LIDAR por raycasting (configurável: nº de feixes, alcance, ruído)
- [x] Occupancy grid com log-odds
- [x] Replanejamento conforme o mapa é descoberto
- [x] Visualização da nuvem de pontos e do mapa de crença sobre o mundo real
- **Pronto quando:** o drone atravessa um mapa que não conhecia e o mapa construído se parece com o real.

### Fase 6b — Extra: chegar só com a direção do destino (pedida em 10/12/2026)

- [x] Bússola contínua (só a direção) e marcador do destino visto pelo sensor (D15, D16)
- [x] Meta virtual na direção + fronteiras de reserva sobre o navegador da Fase 6 (D17)
- [x] Bug de bússola para comparar, voando junto na página `fase6b.html`
- **Pronto quando:** o drone chega em todos os cenários sem saber onde o destino fica, e o Bug mostra onde a falta de mapa atrapalha.

### Fase 7 — Polimento e portfólio (≈ 3–5 dias, em paralelo ao fim)

- [x] Modo benchmark e métricas (seção 9): `npm run benchmark` e página `benchmark.html`, com resposta a degrau e robustez (massa × vento)
- [x] README, GIFs, vídeo curto (1 min, na página inicial)
- [x] Write-up técnico (`docs/writeup.md`)
- [x] Limpeza de código e testes (navegação entre páginas, README, ADR-030, testes do benchmark)
- [x] Página inicial de portfólio (o hello world foi para `fase0.html`)
- **Pronto quando:** alguém que não conhece o projeto entende o que ele faz pela página inicial e pelo README, e os números do README saem de um comando.

> **Folga:** o cronograma soma ~10–11 semanas de trabalho. Contar com Natal/Ano Novo e imprevistos. Se apertar, a Fase 6 é a primeira a cair, depois a parte "agressiva" da Fase 4.

---

## 6. Stack de software e ferramentas

### Núcleo

| Ferramenta            | Uso                                                                |
| --------------------- | ------------------------------------------------------------------ |
| **TypeScript**        | Linguagem principal (tipagem ajuda muito com vetores/referenciais) |
| **Vite**              | Servidor de desenvolvimento e build                                |
| **Three.js**          | Renderização 3D                                                    |
| **Vitest**            | Testes unitários (física, controle, planejamento)                  |
| **ESLint + Prettier** | Padronização de código                                             |
| **Git + GitHub**      | Versionamento; GitHub Pages para a demo                            |

### Interface e análise

| Ferramenta                   | Uso                                                              |
| ---------------------------- | ---------------------------------------------------------------- |
| **lil-gui** ou **Tweakpane** | Painéis de parâmetros (ganhos, massa, ruído)                     |
| **uPlot** (ou Chart.js)      | Gráficos de telemetria em tempo real (rápido para muitos pontos) |
| **Web Workers**              | Planejamento fora da thread principal                            |
| **Gamepad API**              | Pilotagem manual com controle                                    |

### Apoio (opcional)

| Ferramenta                          | Uso                                                                                           |
| ----------------------------------- | --------------------------------------------------------------------------------------------- |
| **Python + NumPy/SciPy/Matplotlib** | Prototipar e validar a dinâmica (ex.: `solve_ivp` como referência) e analisar logs exportados |
| **Jupyter**                         | Notas de modelagem e ajuste de ganhos fora do navegador                                       |
| **VS Code**                         | Editor                                                                                        |
| **Excalidraw/draw.io**              | Diagramas de referenciais e arquitetura                                                       |

---

## 7. O que estudar (por fase)

| Tema                                                                              | Fase | Prioridade |
| --------------------------------------------------------------------------------- | ---- | ---------- |
| Rotações, quatérnios, ângulos de Euler, gimbal lock                               | 0–2  | Essencial  |
| Newton-Euler para corpo rígido                                                    | 1–2  | Essencial  |
| Modelo do quadricóptero: empuxo, torques, mixer                                   | 1–2  | Essencial  |
| Integração numérica (Euler, semi-implícito, RK4), passo fixo                      | 1    | Essencial  |
| PID prático: saturação, anti-windup, filtro derivativo                            | 1    | Essencial  |
| Controle em cascata e separação de bandas                                         | 1–2  | Essencial  |
| Grafos e busca: A*, heurísticas admissíveis                                       | 3    | Essencial  |
| Espaço de configuração e inflação de obstáculos                                   | 3    | Essencial  |
| Trajetórias polinomiais, minimum snap                                             | 4    | Importante |
| Planicidade diferencial                                                           | 4    | Importante |
| Controle geométrico em SE(3)                                                      | 4    | Opcional   |
| RRT / RRT*                                                                        | 3–5  | Importante |
| Replanejamento (D* Lite) e desvio reativo (campos potenciais, velocity obstacles) | 5    | Importante |
| Boids (movimento de bandos)                                                       | 5    | Opcional   |
| Raycasting, occupancy grid, log-odds                                              | 6    | Bônus      |
| Filtros (complementar, Kalman/EKF)                                                | —    | Bônus      |

---

## 8. Referências

### Cursos e textos de entrada

- **Coursera — _Robotics: Aerial Robotics_** (UPenn, Vijay Kumar). Dinâmica, controle e trajetórias de quadricópteros; é a principal porta de entrada do projeto.
- **R. W. Beard — _Quadrotor Dynamics and Control_** (notas, BYU, 2008). Derivação didática do modelo.
- **J. Solà — _Quaternion kinematics for the error-state Kalman filter_** (2017). Referência excelente e gratuita sobre quatérnios e convenções.
- **Red Blob Games** (redblobgames.com). As explicações mais claras de A* e busca em grafos.
- **G. Fiedler — "Fix Your Timestep!"** (gafferongames.com). Como fazer o laço de física com passo fixo.

### Livros

- **S. LaValle — _Planning Algorithms_** (gratuito online). RRT, espaço de configuração, planejamento em geral.
- **S. Thrun, W. Burgard, D. Fox — _Probabilistic Robotics_.** Occupancy grids e filtros (Fases 6 e bônus).
- **R. W. Beard, T. W. McLain — _Small Unmanned Aircraft: Theory and Practice_.** Mais focado em asa fixa, mas ótimo para arquitetura de guiagem e controle.

### Artigos

- **Mellinger & Kumar (2011)** — _Minimum Snap Trajectory Generation and Control for Quadrotors_, ICRA. Base da Fase 4.
- **Richter, Bry & Roy (2013/2016)** — _Polynomial Trajectory Planning for Aggressive Quadrotor Flight in Dense Indoor Environments_. Formulação prática de minimum snap com alocação de tempo.
- **Mueller, Hehn & D'Andrea (2015)** — _A Computationally Efficient Motion Primitive for Quadrocopter Trajectory Generation_, IEEE T-RO. Alternativa mais simples e rápida, útil para replanejamento.
- **Lee, Leok & McClamroch (2010)** — _Geometric Tracking Control of a Quadrotor UAV on SE(3)_, CDC. Controle geométrico (opcional).
- **Hart, Nilsson & Raphael (1968)** — o artigo original do A*.
- **Karaman & Frazzoli (2011)** — _Sampling-based Algorithms for Optimal Motion Planning_ (RRT*).
- **Koenig & Likhachev (2002)** — _D\* Lite_.
- **Fiorini & Shiller (1998)** — _Motion Planning in Dynamic Environments Using Velocity Obstacles_.
- **Förster (2015)** — identificação de sistema do Crazyflie 2.0 (ETH Zurich). Parâmetros reais publicados de um drone pequeno, úteis para validar o modelo.
- **Zhou et al. — Fast-Planner (2019) e EGO-Planner (2021).** Estado da arte em planejamento rápido de quadricópteros; para inspiração, não para implementar inteiro.

### Documentação de referência

- **PX4 — documentação da arquitetura de controle** (controle em cascata, taxas, mixer). Bom para comparar com um sistema real.
- **Betaflight — modos de voo e "rates"** (para o modo manual estilo FPV).
- **Three.js — documentação e exemplos.**

---

## 9. Métricas e validação

### Validação física (testes automatizados)

- Hover: em equilíbrio, empuxo total = m·g e o drone não deriva
- Queda livre sem motores: aceleração = −g
- Rotação livre sem torques: momento angular conservado
- Quatérnio permanece unitário ao longo do tempo
- Resultado próximo de uma integração de referência (Python `solve_ivp`) para a mesma entrada

### Validação de controle

- Resposta a degrau: sobressinal, tempo de acomodação e erro em regime
- Robustez: variar massa ±20% e adicionar vento

### Métricas de navegação (modo benchmark)

- Taxa de sucesso em N execuções com seeds diferentes
- Tempo até o destino e comprimento do caminho
- Distância mínima a obstáculos (clearance)
- Número de colisões e de replanejamentos
- Tempo de cômputo do planejador

---

## 10. Decisões em aberto

| #   | Decisão                                  | Opções                                                                                               | Quando decidir | Recomendação inicial                                                                 |
| --- | ---------------------------------------- | ---------------------------------------------------------------------------------------------------- | -------------- | ------------------------------------------------------------------------------------ |
| D1  | Drone de referência (parâmetros físicos) | Crazyflie (~30 g, parâmetros publicados) · FPV 5" (~0,5–0,7 kg, mais rápido) · parâmetros inventados | Fase 1         | **Decidido (08/12): Crazyflie 2.0** (ADR-007); preset "FPV" depois                   |
| D2  | Biblioteca de matemática                 | Classes do Three.js · gl-matrix · biblioteca própria                                                 | Fase 2         | **Decidido (08/12): própria** (ADR-010)                                              |
| D3  | Integrador                               | Euler semi-implícito · RK4                                                                           | Fase 1         | **Decidido (08/12): os dois implementados, RK4 padrão** (ADR-008)                    |
| D4  | Lei de controle de atitude               | PID em ângulos de Euler · erro por quatérnio · geométrico SE(3)                                      | Fase 2         | **Decidido (08/12): erro por quatérnio** (ADR-011); geométrico se sobrar tempo       |
| D5  | Resolução da grade de voxels             | Fixa (ex.: 0,5 m) · configurável · octree                                                            | Fase 3         | **Decidido (08/12): 0,5 m, 0,25 m opcional** (ADR-014)                               |
| D6  | Planejador global                        | A* · Theta* · RRT*                                                                                   | Fase 3         | **Decidido (08/12): A\* 26-vizinhos, octil** (ADR-015)                               |
| D7  | Gerador de trajetória                    | Minimum snap · minimum jerk · primitivas de Mueller                                                  | Fase 4         | **Decidido (08/12): minimum snap** (ADR-017)                                         |
| D8  | Estratégia de desvio dinâmico            | Replanejar A* em alta frequência · D* Lite · campos potenciais · velocity obstacles · MPC            | Fase 5         | **Decidido (08/12): replanejamento rápido + camada reativa** (ADR-020)               |
| D9  | Comportamento dos obstáculos             | Aleatório · waypoints · boids · roteiros fixos                                                       | Fase 5         | **Decidido (08/12): waypoints aleatórios com seed** (ADR-021)                        |
| D10 | Estado do drone                          | Perfeito (verdade) · com ruído + estimador                                                           | Fase 2 / bônus | Perfeito no MVP                                                                      |
| D11 | Interface                                | TS puro + lil-gui · framework (React/Svelte)                                                         | Fase 0         | **Decidido (08/12): TS puro + lil-gui** (ADR-005)                                    |
| D12 | Nome do projeto                          | —                                                                                                    | Quando quiser  | —                                                                                    |
| D13 | Sensor da Fase 6                         | LIDAR 2D · LIDAR 3D multicanal · câmera de profundidade · multi-ranger                               | Fase 6         | **Decidido (09/12): LIDAR 3D de 16 canais** (ADR-023)                                |
| D14 | Como tratar o espaço desconhecido        | Livre (otimista) · ocupado (pessimista) · custo extra                                                | Fase 6         | **Decidido (09/12): livre + replanejar + só entrar no que já viu** (ADR-025)         |
| D15 | Direção do destino (fase extra)          | Contínua (bússola) · só na largada                                                                   | Fase 6b        | **Decidido (10/12): contínua, 3D, sem distância** (ADR-027)                          |
| D16 | Como saber que chegou (fase extra)       | Marcador visto pelo sensor · distância conhecida                                                     | Fase 6b        | **Decidido (10/12): marcador a até 6 m, à vista** (ADR-027)                          |
| D17 | Busca só com a direção                   | A* repetido + meta virtual + fronteiras · D* Lite                                                    | Fase 6b        | **Decidido (10/12): A\* repetido com meta virtual; Bug para comparar** (ADR-028/029) |

> Registrar cada decisão tomada em `docs/decisoes.md` com data, opção escolhida e motivo (formato ADR simples).

---

## 11. Riscos e armadilhas conhecidas

| Risco                                                           | Como mitigar                                                                                  |
| --------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| Confusão de referenciais (ENU × Three.js, corpo × mundo)        | Convenções da seção 4, conversão só no render, testes com rotações conhecidas                 |
| Instabilidade numérica ("o drone explode")                      | Passo fixo pequeno, RK4, normalizar quatérnio, limitar `dt` após a aba ficar em segundo plano |
| Ajuste de ganhos interminável                                   | Começar pelo laço mais interno, dar bandas bem separadas, usar telemetria                     |
| Planejador lento travando a interface                           | Web Worker, limitar o tamanho do mapa, heurística boa                                         |
| Escopo crescendo demais                                         | Critérios de "pronto" por fase; bônus só depois do MVP                                        |
| Aba do navegador em segundo plano pausa `requestAnimationFrame` | Limitar o acúmulo de tempo ao voltar (não tentar "recuperar" minutos de física)               |
| Bugs difíceis de reproduzir com aleatoriedade                   | RNG com seed + gravar e reproduzir cenários                                                   |
| Perder a motivação no meio                                      | Algo visual e jogável já na Fase 1; publicar progresso                                        |

---

## 12. Como vamos trabalhar

- **Uma conversa por etapa** (ou subetapa) dentro do projeto, começando com: fase atual, o que já está pronto e o objetivo da sessão.
- **Contexto:** anexar os arquivos relevantes ou o link do repositório. Se o projeto estiver numa pasta conectada no app desktop, consigo ler e editar direto.
- **Ciclo de cada etapa:**
  1. Teoria do necessário (curta, com a matemática que vai virar código)
  2. Implementação em pedaços pequenos e testáveis
  3. Testes e validação
  4. Visualização/telemetria para _ver_ que funciona
  5. Atualizar este documento (checklists, decisões, aprendizados)
- **Você implementa ou revisa linha a linha as partes centrais** (dinâmica, controle, A*), para aprender de fato; posso gerar mais livremente o que é infraestrutura (UI, build, gráficos).
- Ao fim de cada fase: commit marcado com tag, GIF curto e uma nota de aprendizados.

---

## 13. Diário de progresso

| Data       | Fase | O que foi feito                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 | Próximo passo                                                                                                      |
| ---------- | ---- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| 06/12/2026 | —    | Escopo definido                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 | Fase 0: setup e estudo de rotações                                                                                 |
| 07/12/2026 | 0    | Repositório, CI, deploy no Pages e hello world 3D no ar; convenções e ADRs em `docs/`                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           | Motores (ADR-003) e D11 confirmados em 08/12; Fase 0 fechada. Próximo: estudo de rotações/Aerial Robotics e Fase 1 |
| 08/12/2026 | 1    | Drone planar 2D: física, RK4 e Euler semi-implícito, cascata com anti-windup, mixer, página `fase1.html` com sliders e telemetria (PR #1). D1 e D3 propostas (ADR-007/008)                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      | Vitor revisar o PR linha a linha, fazer os experimentos de `docs/fase1-modelo.md` e D1/D3 confirmadas em 08/12     |
| 08/12/2026 | 2    | Quadricóptero 3D: matemática própria, 6-DOF com motores e arrasto, mixer X, cascata posição → atitude → taxa, modos ângulo/acro, waypoints, câmeras e `fase2.html`; validação contra SciPy (PR #3). D2/D4 confirmadas em 08/12 (ADR-010/011)                                                                                                                                                                                                                                                                                                                                                                                                                                    | Vitor revisar o código, fazer os experimentos de `docs/fase2-modelo.md` e pilotar no manual                        |
| 08/12/2026 | 3    | Mapa de voxels, editor com 5 cenários prontos e JSON, inflação (margem 0,15 m), A\* 3D com 26 vizinhos e heurística octil, simplificação por linha de visada, voo autônomo com a missão da Fase 2 e colisão drone × voxels; página `fase3.html` (PR #6). D5/D6 e margem confirmadas em 08/12 (ADR-014/015/016)                                                                                                                                                                                                                                                                                                                                                                  | Vitor revisar o A\* linha a linha e fazer os experimentos de `docs/fase3-planejamento.md`; depois, Fase 4          |
| 08/12/2026 | 4    | Trajetória minimum snap por sistema linear (minimum jerk opcional), alocação de tempo com limites de velocidade, aceleração, empuxo e inclinação, correção de colisão por inserção de pontos, feedforward por planicidade diferencial (jerk → taxa, ψ̇) e compensação de arrasto; página `fase4.html` com perfis Passeio/Padrão/FPV. Labirinto 40% mais rápido, erro de seguimento ≤ 6 cm. D7 = minimum snap (ADR-017); ADR-018/019 confirmadas em 08/12                                                                                                                                                                                                                         | Vitor revisar `trajetoria.ts` e o feedforward linha a linha; depois, Fase 5                                        |
| 08/12/2026 | 5    | Pássaros e pessoas com waypoints aleatórios e seed (3 níveis), sensor de alcance com linha de visada, rastreador α-β e previsão por velocidade constante, conflito no tempo, replanejamento em voo a partir do estado atual (marcando o rastro futuro no mapa de crença), freio/espera e camada reativa (CPA); "gerar surpresa" e benchmark na página `fase5.html` (PR #10). Chegou em 446 de 450 voos (99%); as 4 falhas explicadas em `docs/fase5-dinamicos.md`. D8, D9 e ADR-022 confirmadas em 08/12 (ADR-020/021/022)                                                                                                                                                      | Vitor revisar `navegadorDinamico.ts` e `obstaculosDinamicos.ts` linha a linha; depois, Fase 6 (LIDAR)              |
| 09/12/2026 | 6    | LIDAR 3D por raycasting (Amanatides & Woo; 120 × 16 feixes, 6 m, ruído de 2 cm, presets 2D e multi-ranger), mapa de ocupação com log-odds (modelo inverso ajustado ao ruído, remoção do chão), mapa começando vazio, replanejamento quando aparece parede no caminho e regra "só entra no que já viu livre"; página `fase6.html` com nuvem de pontos, mapa de crença sobre o mundo verdadeiro e benchmark. 100 de 100 voos chegaram; mapa com 95–100% das células conhecidas certas. Achado: integrador de velocidade acumulava nas freadas (ADR-026, vale para a Fase 5). ADR-023 a 026 confirmadas em 09/12                                                                   | Vitor revisar `mapaOcupacao.ts` e `raycast.ts` linha a linha; depois, Fase 7 (polimento)                           |
| 10/12/2026 | 6b   | Fase extra: o drone só sabe a direção do destino (bússola) e um marcador visto a até 6 m. Meta virtual = célula alcançável mais distante no raio da bússola, fronteiras quando a direção é um beco, compromisso para não ir e voltar; Bug de bússola para comparar; cenários "Beco em U" e "Sala com porta nos fundos"; página `fase6b.html` (PR #12, mergeado). 70 de 70 voos chegaram (também com 5° de ruído), 0–12% mais lentos que a Fase 6; o Bug falhou nos 20 voos do beco em U e do labirinto. D15–D17 confirmadas em 10/12 (ADR-027 a 029)                                                                                                                            | Vitor revisar `metaDirecao.ts` linha a linha; depois, Fase 7 (polimento)                                           |
| 10/12/2026 | 7    | Polimento e portfólio: benchmark unificado (`src/sim/benchmark.ts`, `npm run benchmark`, `benchmark.html` num Web Worker) com as métricas da seção 9; 175 de 175 voos chegaram sem colisão (Fases 4, 5, 6 e 6b; o Bug chegou em 50 de 70). Ensaios de controle: degrau de 1 m com 1,3% de sobressinal e 1,7 s de acomodação; robusto a ±20% de massa com vento de até 4 m/s; com ±40% ou vento de 6 m/s o integrador (limitado pelo anti-windup) não apaga o erro e o seguidor fica esperando para começar. Página inicial de portfólio com vídeos, vídeo de 1 min, README e write-up novos, navegação única entre páginas, ADR-030 (proposta). Revisão geral entregue ao Vitor | Fechamento                                                                                                         |
| 10/12/2026 | 7    | Fechamento: PR #16 mergeado; Vitor aceitou ADR-009, 012, 013 e 030 e decidiu encerrar o projeto aqui. Último ajuste: o seguidor começa a trajetória depois de 6 s de decolagem mesmo sem chegar ao ponto inicial (antes ficava pairando para sempre com massa ±40% ou vento de 6 m/s); README em inglês (`README.en.md`)                                                                                                                                                                                                                                                                                                                                                        | Projeto encerrado; extensões possíveis na seção 14 e na revisão geral                                              |

---

## 14. Ideias para depois

- Corridas de drone: drone autônomo vs. tempo de um piloto humano no mesmo percurso
- Gates de corrida e planejamento de tempo mínimo
- Missões com vários destinos (problema do caixeiro-viajante)
- Enxame de drones com desvio mútuo (ORCA)
- Braço robótico com hardware real (projeto seguinte), reaproveitando a biblioteca de matemática e o visualizador
