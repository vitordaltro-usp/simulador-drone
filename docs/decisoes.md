# Registro de decisões

Formato ADR simples: cada decisão tomada ganha uma entrada com data, opção escolhida e motivo. As decisões ainda abertas ficam na tabela do fim, com a recomendação inicial do escopo.

Status possíveis: **Aceita**, **Proposta** (sugerida, falta o Vitor confirmar), **Substituída** (por outra ADR).

---

## ADR-001: Stack de software

- **Data:** 06/12/2026
- **Status:** Aceita (definida no escopo)
- **Decisão:** TypeScript + Vite + Three.js + Vitest + ESLint/Prettier, deploy no GitHub Pages.
- **Motivo:** roda inteiro no navegador, tipagem ajuda com vetores e referenciais, Vitest testa o núcleo sem navegador.

## ADR-002: Convenções de unidades, referenciais e quatérnios

- **Data:** 06/12/2026
- **Status:** Aceita (definida no escopo)
- **Decisão:** SI no núcleo; mundo ENU (z para cima); corpo FLU; quatérnio de Hamilton `(w, x, y, z)` corpo → mundo; conversão para y-up do Three.js só em `src/render/`. Detalhes em [convencoes.md](convencoes.md).
- **Motivo:** convenções padrão da robótica (ROS REP-103) e do texto de Solà; isolar o Three.js evita misturar dois sistemas de eixos.

## ADR-003: Numeração e sentido dos motores (X)

- **Data:** 06/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** padrão "Quadrotor X" do PX4: M1 frente-direita CCW, M2 trás-esquerda CCW, M3 frente-esquerda CW, M4 trás-direita CW.
- **Motivo:** o escopo usa o PX4 como referência de arquitetura e de mixer, então comparar com a documentação dele fica direto.
- **Alternativa:** numeração do Betaflight (útil se o modo manual imitar um FPV real). Trocar depois da Fase 1 seria caro.

## ADR-004: Núcleo isolado de navegador, verificado pelo lint

- **Data:** 06/12/2026
- **Status:** Aceita (princípio do escopo; a forma de garantir é proposta)
- **Decisão:** `core/`, `physics/`, `control/`, `planning/`, `perception/`, `world/` e `sim/` não importam `three`, `render/` nem `ui/`, e não usam `window`, `document`, `requestAnimationFrame` nem `Math.random`. O ESLint acusa erro.
- **Motivo:** permite testes automatizados, execução headless, simulação mais rápida que o tempo real e determinismo.

## ADR-005: Interface em TS puro + lil-gui (D11)

- **Data:** 06/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** sem framework de UI por enquanto; painéis com lil-gui. Reavaliar se o editor de mapa crescer muito.
- **Motivo:** recomendação inicial do escopo; menos peças para aprender agora, e nada no núcleo depende dessa escolha.

## ADR-006: Build com caminhos relativos

- **Data:** 06/12/2026
- **Status:** Aceita
- **Decisão:** `base: './'` no Vite.
- **Motivo:** o mesmo build funciona em `usuario.github.io/<repo>/` qualquer que seja o nome do repositório (D12 ainda aberta).

## ADR-007: Drone de referência: Crazyflie 2.0 (D1)

- **Data:** 08/12/2026
- **Status:** Proposta (recomendação do escopo; falta o Vitor confirmar)
- **Decisão:** parâmetros do Crazyflie 2.0 (27 g, Ixx = 1,395·10⁻⁵ kg·m², braço 46 mm, ~0,148 N por motor), de Förster (2015). Preset "FPV" fica para depois.
- **Motivo:** parâmetros publicados permitem validar o modelo contra a literatura. Detalhes em [fase1-modelo.md](fase1-modelo.md).

## ADR-008: Integradores: Euler semi-implícito e RK4, RK4 padrão (D3)

- **Data:** 08/12/2026
- **Status:** Proposta (recomendação do escopo; falta o Vitor confirmar)
- **Decisão:** os dois implementados em `src/physics/integradores.ts`, selecionáveis na interface; RK4 é o padrão. Passo fixo de 2 ms (500 Hz).
- **Motivo:** comparar os dois é objetivo de aprendizado; o teste de convergência confirma 1ª e 4ª ordem.

## ADR-009: Ganhos normalizados e PD na posição por padrão

- **Data:** 08/12/2026
- **Status:** Proposta
- **Decisão:** os PIDs devolvem acelerações (m/s², rad/s²), não forças, e o laço de posição começa com ki = 0. Anti-windup por integração condicional; mixer com prioridade para o momento.
- **Motivo:** ganhos independentes da massa e lidos direto como ωn² e 2ζωn; com o peso compensado, o PD não tem erro em regime e evita o sobressinal que o integrador traz. O integrador fica para corrigir erro de modelo (carga, vento).

---

## Decisões em aberto

| #   | Decisão                       | Quando decidir | Recomendação inicial                                 |
| --- | ----------------------------- | -------------- | ---------------------------------------------------- |
| D2  | Biblioteca de matemática      | Fase 2         | Própria e pequena                                    |
| D4  | Lei de controle de atitude    | Fase 2         | Erro por quatérnio; geométrico SE(3) se sobrar tempo |
| D5  | Resolução da grade de voxels  | Fase 3         | Fixa e configurável; octree só se precisar           |
| D6  | Planejador global             | Fase 3         | A\* primeiro                                         |
| D7  | Gerador de trajetória         | Fase 4         | Minimum jerk/snap por segmentos                      |
| D8  | Estratégia de desvio dinâmico | Fase 5         | Replanejamento rápido + camada reativa local         |
| D9  | Comportamento dos obstáculos  | Fase 5         | Waypoints aleatórios com seed, depois boids          |
| D10 | Estado do drone               | Fase 2 / bônus | Perfeito no MVP                                      |
| D12 | Nome do projeto               | Quando quiser  | (nome provisório: `simulador-drone`)                 |
