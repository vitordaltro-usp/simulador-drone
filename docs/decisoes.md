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
- **Status:** Proposta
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
- **Status:** Proposta
- **Decisão:** sem framework de UI por enquanto; painéis com lil-gui. Reavaliar se o editor de mapa crescer muito.
- **Motivo:** recomendação inicial do escopo; menos peças para aprender agora, e nada no núcleo depende dessa escolha.

## ADR-006: Build com caminhos relativos

- **Data:** 06/12/2026
- **Status:** Aceita
- **Decisão:** `base: './'` no Vite.
- **Motivo:** o mesmo build funciona em `usuario.github.io/<repo>/` qualquer que seja o nome do repositório (D12 ainda aberta).

---

## Decisões em aberto

| #   | Decisão                       | Quando decidir | Recomendação inicial                                          |
| --- | ----------------------------- | -------------- | ------------------------------------------------------------- |
| D1  | Drone de referência           | Fase 1         | Crazyflie para validar contra a literatura; depois preset FPV |
| D2  | Biblioteca de matemática      | Fase 2         | Própria e pequena                                             |
| D3  | Integrador                    | Fase 1         | Implementar Euler semi-implícito e RK4; RK4 como padrão       |
| D4  | Lei de controle de atitude    | Fase 2         | Erro por quatérnio; geométrico SE(3) se sobrar tempo          |
| D5  | Resolução da grade de voxels  | Fase 3         | Fixa e configurável; octree só se precisar                    |
| D6  | Planejador global             | Fase 3         | A\* primeiro                                                  |
| D7  | Gerador de trajetória         | Fase 4         | Minimum jerk/snap por segmentos                               |
| D8  | Estratégia de desvio dinâmico | Fase 5         | Replanejamento rápido + camada reativa local                  |
| D9  | Comportamento dos obstáculos  | Fase 5         | Waypoints aleatórios com seed, depois boids                   |
| D10 | Estado do drone               | Fase 2 / bônus | Perfeito no MVP                                               |
| D11 | Interface                     | Fase 0         | Ver ADR-005 (proposta)                                        |
| D12 | Nome do projeto               | Quando quiser  | (nome provisório: `simulador-drone`)                          |
