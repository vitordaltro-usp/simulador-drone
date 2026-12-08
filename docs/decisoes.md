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
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** parâmetros do Crazyflie 2.0 (27 g, Ixx = 1,395·10⁻⁵ kg·m², braço 46 mm, ~0,148 N por motor), de Förster (2015). Preset "FPV" fica para depois.
- **Motivo:** parâmetros publicados permitem validar o modelo contra a literatura. Detalhes em [fase1-modelo.md](fase1-modelo.md).

## ADR-008: Integradores: Euler semi-implícito e RK4, RK4 padrão (D3)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** os dois implementados em `src/physics/integradores.ts`, selecionáveis na interface; RK4 é o padrão. Passo fixo de 2 ms (500 Hz).
- **Motivo:** comparar os dois é objetivo de aprendizado; o teste de convergência confirma 1ª e 4ª ordem.

## ADR-009: Ganhos normalizados e PD na posição por padrão

- **Data:** 08/12/2026
- **Status:** Proposta
- **Decisão:** os PIDs devolvem acelerações (m/s², rad/s²), não forças, e o laço de posição começa com ki = 0. Anti-windup por integração condicional; mixer com prioridade para o momento.
- **Motivo:** ganhos independentes da massa e lidos direto como ωn² e 2ζωn; com o peso compensado, o PD não tem erro em regime e evita o sobressinal que o integrador traz. O integrador fica para corrigir erro de modelo (carga, vento).

## ADR-010: Biblioteca de matemática própria (D2)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** `src/core/vec3.ts` e `src/core/quat.ts`, escritos no projeto: objetos imutáveis `{x, y, z}` e `{w, x, y, z}` com funções puras. Sem gl-matrix e sem as classes do Three.js no núcleo.
- **Motivo:** recomendação do escopo. São ~250 linhas, cada fórmula fica visível para revisar, as convenções (Hamilton, corpo → mundo) ficam garantidas por testes e o núcleo continua sem Three.js (ADR-004).
- **Alternativas:** gl-matrix (rápida, mas usa arrays mutáveis e convenção `(x, y, z, w)`); classes do Three.js (proibidas no núcleo pelo lint).

## ADR-011: Controle de atitude por erro de quatérnio (D4)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** `e = 2·sinal(w)·vetorial(q* ⊗ q_ref)` vira taxa angular desejada por um ganho P, como no PX4. A atitude desejada vem da direção do empuxo e do rumo (Mellinger & Kumar, 2011).
- **Motivo:** sem gimbal lock, caminho mais curto, e o erro já sai no referencial do corpo, que é onde o laço de taxa trabalha.
- **Alternativas:** PID em ângulos de Euler (mais intuitivo, mas quebra perto de 90° de arfagem e mistura eixos em manobras grandes); controle geométrico em SE(3) (Lee et al., 2010), que fica para a Fase 4 se sobrar tempo.

## ADR-012: Modelo dos motores e do arrasto

- **Data:** 08/12/2026
- **Status:** Proposta
- **Decisão:** motor como atraso de 1ª ordem na velocidade (τ_m = 20 ms), empuxo `k_F·Ω²` e torque `κ·f`; arrasto linear no corpo. Valores em [fase2-modelo.md](fase2-modelo.md), seção 2.
- **Motivo:** é o modelo pedido no escopo e o mínimo que faz o atraso do motor limitar o laço de taxa, como num drone real. τ_m e o arrasto são estimativas; o resto vem de Förster (2015).

## ADR-013: Ganhos da cascata 3D com integrador na velocidade

- **Data:** 08/12/2026
- **Status:** Proposta
- **Decisão:** posição P → velocidade PI → atitude P → taxa PID (D pequeno). O integrador na velocidade fica ligado por padrão (ki = 1 em x/y, 2 em z), diferente do ADR-009 da Fase 1.
- **Motivo:** com a banda de posição mais baixa (limitada pelo atraso do motor), 20% de carga sem integrador deixaria 0,33 m de erro. No laço de velocidade o integrador quase não causa sobressinal (~1% no degrau de 1 m).

## ADR-014: Grade de voxels densa, voxel de 0,5 m (D5)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** grade densa (`Uint8Array`, 1 byte por célula) com resolução fixa por mapa. Padrão 0,5 m; a página oferece 0,25 m (reamostra o mapa atual). Cenários prontos de 20 × 20 × 6 células (10 m × 10 m × 3 m).
- **Motivo:** recomendação do escopo. É o formato mais simples de ler, desenhar e salvar; 2400 células (ou 19 200 a 0,25 m) cabem com folga e o A\* roda em poucos milissegundos. 0,5 m deixa desenhar paredes rápido e, com a margem de 0,15 m, um corredor de 1 voxel ainda é voável pelo Crazyflie.
- **Alternativas:** octree (economiza memória em mapas grandes e vazios, mas complica o A\* e o editor; só se o desempenho pedir); resolução por região.

## ADR-015: A\* 3D com 26 vizinhos, heurística octil e sem cortar quina (D6)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** A\* em grade, 26 vizinhos com custos 1/√2/√3, heurística octil 3D (padrão; euclidiana e zero ficam selecionáveis para comparação), desempate por maior g, heap binário com reinserção em vez de "decrease-key". Diagonal só vale se todas as células intermediárias estão livres. Depois, simplificação gulosa por linha de visada.
- **Motivo:** recomendação do escopo (determinístico e fácil de depurar). A octil é a heurística admissível mais informada para essa grade (179 células expandidas no labirinto contra 1132 do Dijkstra). A regra de quina, junto com a inflação por caixa (ADR-016), garante que o segmento entre centros fica fora dos obstáculos engordados (demonstração em [fase3-planejamento.md](fase3-planejamento.md), seção 2).
- **Alternativas:** Theta\* (caminho em qualquer ângulo direto da busca; dá para comparar depois com a simplificação); RRT\* (melhor para espaços grandes e contínuos, mas aleatório e mais difícil de depurar); 6 vizinhos (caminhos em "escada", mais longos).

## ADR-016: Margem de segurança de 0,15 m, inflação por caixa e seguimento parando nos waypoints

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** cada voxel é engordado por uma caixa de `margem` (0,15 m = raio do Crazyflie de 7 cm + 8 cm de folga); o chão conta como obstáculo. A linha de visada usa o mesmo teste (segmento × caixa engordada). O drone segue os waypoints com a `Missao` da Fase 2, parando em cada um (10 cm, 0,3 m/s). Colisão: esfera de 7 cm contra os voxels do mundo a 500 Hz; ao bater, o drone desarma e congela.
- **Motivo:** caixa em vez de esfera simplifica a inflação e a linha de visada e é um pouco mais conservadora nos cantos. Parar nos cantos faz o controlador seguir quase uma reta entre os pontos, que é o que o planejador garantiu; a folga mínima medida no labirinto foi 0,18 m. A trajetória suave é a Fase 4.
- **Alternativas:** inflação esférica (cantos arredondados, um pouco menos conservadora); campo de distância (EDT) com custo por proximidade no A\*; seguir o caminho sem parar (rápido, mas cortaria as curvas sem uma trajetória planejada).

## ADR-017: Trajetória minimum snap por trechos (D7)

- **Data:** 08/12/2026
- **Status:** Aceita (escolhida pelo Vitor em 08/12/2026)
- **Decisão:** polinômio de grau 7 por trecho entre waypoints, minimizando ∫‖snap‖², parado nas pontas, resolvido como sistema linear (continuidade até a 6ª derivada). O mesmo código faz minimum jerk (grau 5), selecionável na página. Detalhes em [fase4-trajetoria.md](fase4-trajetoria.md), seção 2.
- **Motivo:** é a base do escopo (Mellinger & Kumar 2011). O snap está ligado à variação do torque, então a trajetória poupa os motores; e a forma fechada (sistema linear) dispensa um otimizador.
- **Alternativas:** minimum jerk (mais simples, um pouco mais rápido com os mesmos limites, menos suave); primitivas de Mueller et al. (2015), um trecho por vez, ótimas para replanejar na Fase 5 mas sem otimizar o percurso inteiro.

## ADR-018: Alocação de tempo por escala e limites padrão da trajetória

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** tempos iniciais por perfil trapezoidal, segmentos retos divididos em pedaços de até 1 m, 8 rodadas de ajuste local por trecho e escala global de tempo para encostar no limite; empuxo e inclinação ajustados aos poucos. Limites padrão 3 m/s, 5 m/s², 30°, 75% do empuxo máximo. Correção de colisão por inserção do ponto médio (Richter et al. 2016), até 10 rodadas.
- **Motivo:** simples de explicar e de testar, e escalar o tempo preserva o caminho. No labirinto o voo ficou ~40% mais rápido que parando, sem violar os limites.
- **Alternativas:** otimizar tempo e snap juntos (Richter et al. 2016; gradiente nos Tᵢ), mais rápido mas bem mais complexo; corredores seguros (Liu et al. 2017).

## ADR-019: Feedforward por planicidade diferencial e compensação de arrasto

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** o seguidor passa velocidade, aceleração, jerk e ψ̇ ao controlador. O jerk vira taxa angular (p, q) pela planicidade diferencial; ψ̇ vira r. A velocidade da trajetória também gera uma aceleração extra que cancela o arrasto linear do modelo nominal. Guinada acompanhando a velocidade horizontal.
- **Motivo:** sem feedforward o drone fica ~2 m atrás da referência e bate; sem a compensação de arrasto fica ~20 cm atrás. Com os dois, o erro máximo nos cenários prontos ficou em 4–6 cm.
- **Alternativas:** controle geométrico em SE(3) (Lee et al. 2010), que usa as mesmas grandezas de forma mais completa; deixar o integrador da velocidade compensar o arrasto (mais lento e com atraso nas curvas).

---

## Decisões em aberto

| #   | Decisão                       | Quando decidir | Recomendação inicial                         |
| --- | ----------------------------- | -------------- | -------------------------------------------- |
| D8  | Estratégia de desvio dinâmico | Fase 5         | Replanejamento rápido + camada reativa local |
| D9  | Comportamento dos obstáculos  | Fase 5         | Waypoints aleatórios com seed, depois boids  |
| D10 | Estado do drone               | Fase 2 / bônus | Perfeito no MVP (a Fase 2 segue assim)       |
| D12 | Nome do projeto               | Quando quiser  | (nome provisório: `simulador-drone`)         |
