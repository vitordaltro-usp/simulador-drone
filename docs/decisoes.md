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
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026, na revisão da Fase 7)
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
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026, na revisão da Fase 7)
- **Decisão:** motor como atraso de 1ª ordem na velocidade (τ_m = 20 ms), empuxo `k_F·Ω²` e torque `κ·f`; arrasto linear no corpo. Valores em [fase2-modelo.md](fase2-modelo.md), seção 2.
- **Motivo:** é o modelo pedido no escopo e o mínimo que faz o atraso do motor limitar o laço de taxa, como num drone real. τ_m e o arrasto são estimativas; o resto vem de Förster (2015).

## ADR-013: Ganhos da cascata 3D com integrador na velocidade

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026, na revisão da Fase 7)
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

## ADR-020: Desvio de obstáculos dinâmicos por replanejamento rápido + camada reativa (D8)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** duas camadas, que leem só o mapa de crença e as trilhas do rastreador. (1) **Replanejamento:** a 20 Hz, confere no tempo se a trajetória atual passa a menos de 0,2 m de onde cada obstáculo vai estar (previsão por velocidade constante, 1,5 s à frente). Se sim, marca no mapa de crença o "rastro futuro" de cada obstáculo (1 s, folga 0,1 m), roda o A\* + minimum snap da Fase 4 a partir do estado atual da referência (posição, velocidade e aceleração) e troca a trajetória sem parar. Com obstáculos à vista, replaneja também a cada 1,5 s, para achar atalhos. Se não acha caminho, freia, espera parado e tenta de novo a cada 0,5 s. (2) **Camada reativa:** se o conflito é iminente (< 1,5 s), empurra a referência para longe do obstáculo (até 0,8 m, proporcional à invasão de 0,35 m); parado, foge pelo ponto de maior aproximação (CPA). O desvio nunca entra numa parede (tenta o pedido, girado ±45°/±90° e para cima).
- **Motivo:** recomendação do escopo; reaproveita todo o planejador das Fases 3 e 4. No benchmark (seção 6 de [fase5-dinamicos.md](fase5-dinamicos.md)) o drone chega em ~99% dos voos, e a camada reativa reduz as batidas em obstáculos móveis à metade ou menos.
- **Alternativas:** D\* Lite (replaneja reaproveitando a busca anterior; o mapa aqui é pequeno e o A\* leva poucos ms, então não compensa ainda); campos potenciais (simples, mas com mínimos locais em corredores); velocity obstacles (bons para vários agentes em espaço aberto, mas não sabem das paredes); MPC (o mais completo e o mais caro; candidato para depois).

## ADR-021: Obstáculos dinâmicos com waypoints aleatórios e seed (D9)

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** pássaros (esfera de 15 cm, voando entre 0,6 e 2,4 m) e pessoas (cápsula de 25 cm × 1,70 m, andando no chão) que sorteiam um destino livre, vão em linha reta com velocidade sorteada, às vezes param, e sorteiam outro. Não atravessam paredes, ignoram o drone e evitam parar na largada e na chegada. Três níveis (fácil: 2 + 1; médio: 4 + 2; difícil: 7 + 4, com velocidades até 1,6 m/s). Tudo com seed: mesma seed, mesmo episódio. "Gerar surpresa" cria um pássaro mirando onde o drone vai estar daqui a ~2 s.
- **Motivo:** recomendação do escopo. É simples, reprodutível (dá para rever uma falha pela seed) e o movimento retilíneo por trechos combina com a previsão por velocidade constante, o que deixa as falhas fáceis de entender (quase todas vêm de mudanças de direção ou de obstáculos que aparecem atrás de uma quina).
- **Alternativas:** _boids_ (bando com coesão/separação/alinhamento; mais bonito e mais difícil de prever, fica para um nível "bando"); roteiros fixos (bons para testes de regressão); agentes que reagem ao drone.

## ADR-022: Sensor de alcance, rastreador α-β e previsão por velocidade constante

- **Data:** 08/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 08/12/2026)
- **Decisão:** sensor a 20 Hz que vê os agentes a até 5 m (da superfície) com linha de visada livre, com ruído gaussiano opcional. Ele já entrega o tipo e um id (associação de dados perfeita). Rastreador α-β (α = 0,7, β = 0,4) por id, que esquece a trilha depois de 1 s sem medida. Previsão: p(t) = p̂ + v̂·(t − t₀). O seguidor de trajetória passa a limitar a guinada a 1,5 rad/s (vale também para a Fase 4).
- **Motivo:** é o mínimo para o desvio funcionar e ser explicável, antes do LIDAR da Fase 6. O limite de guinada veio de uma falha encontrada no benchmark: quando o replanejamento manda o drone "dar ré", o rumo pularia 180° de uma vez, e um erro de guinada tão grande atrapalha o controle da inclinação (o erro de atitude por quatérnio mistura os eixos); o drone saía da trajetória e batia.
- **Alternativas:** filtro de Kalman com modelo de velocidade constante (ganhos que se adaptam ao ruído; o α-β é o caso de regime permanente dele); associação de dados por vizinho mais próximo ou JPDA (necessária na Fase 6, quando o LIDAR devolver só pontos); previsão com aceleração constante (reage melhor a curvas, mas amplifica o ruído).

## ADR-023: LIDAR 3D de 16 canais por raycasting (D13)

- **Data:** 09/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 09/12/2026)
- **Decisão:** LIDAR preso no centro do drone, 120 feixes por volta × 16 canais de −25° a +25°, alcance de 6 m, ruído gaussiano de 2 cm na distância, 10 varreduras por segundo. As direções são fixas no corpo e giram com a atitude. Cada raio anda pela grade de voxels pelo algoritmo de Amanatides & Woo (1987) e para no primeiro voxel ocupado, no chão ou no alcance. Varredura instantânea, pose perfeita (D10), sem os obstáculos móveis da Fase 5. Presets "2D, 1 canal" e "Multi-ranger (5 feixes)" para comparar. Detalhes em [fase6-lidar.md](fase6-lidar.md), seção 2.
- **Motivo:** com 16 canais o drone vê o chão, o alto das colunas e a janela do cenário "Janela no alto", e chegou em 100 de 100 voos. Com 1 canal (2D) ou 5 feixes ele bate ou fica esperando (seção 5). O raycasting por faces é exato e barato (~1,2 ms por varredura).
- **Alternativas:** LIDAR 2D (mais barato, mas não vê acima nem abaixo do plano dele); câmera de profundidade (campo de visão estreito, mais parecido com um drone real pequeno); simular a distorção de movimento da varredura giratória (mais realista, pouco ganho aqui).

## ADR-024: Mapa de ocupação 3D com log-odds e modelo inverso do sensor

- **Data:** 09/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 09/12/2026)
- **Decisão:** mesma grade de 0,5 m do mundo. Log-odds com p = 0,7 no acerto e 0,4 na passagem, preso em [−2; 3,5]; parede se L > 0,5 (um acerto basta). Por varredura, cada célula muda no máximo uma vez, e ocupado ganha de livre. Célula acertada = ponto medido + 4σ + 1 cm adiante no feixe. Pontos a menos de 10 cm do chão são chão. A célula do próprio drone é sempre livre. Feixe sem retorno limpa até o alcance. Detalhes em [fase6-lidar.md](fase6-lidar.md), seção 3.
- **Motivo:** é o modelo clássico (Thrun, Burgard & Fox, cap. 9) e cada ajuste resolveu um erro medido: paredes engrossadas pelo ruído, paredes falsas no chão e nas quinas, o drone "dentro de uma parede". O mapa final acerta 95–100% das células conhecidas e marca 92–100% das paredes que ficaram à vista.
- **Alternativas:** octree (OctoMap; economiza memória em mapas grandes, desnecessário com 2 400 células); mapa de distâncias (TSDF/ESDF; superfícies mais precisas e distância pronta para o planejador, bem mais complexo); grade mais fina (0,25 m; mais detalhe, 8× mais células).

## ADR-025: Desconhecido = livre, replanejar ao descobrir paredes e só entrar no que já foi visto (D14)

- **Data:** 09/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 09/12/2026)
- **Decisão:** o A\* trata o desconhecido como livre (otimista). A cada varredura que cria paredes, o navegador da Fase 5 confere o resto da trajetória com a margem; se ela bate, replaneja do estado atual (ou freia, se não achar caminho). O trecho da trajetória dentro da distância de frenagem + 0,3 m precisa estar em células já vistas livres; senão o drone freia e espera. A freada mira um ponto sobre a trajetória. Na exploração a velocidade máxima é 2 m/s; a margem continua 0,15 m (ADR-016).
- **Motivo:** o otimismo é o que deixa o drone atravessar um mapa que não conhece (o pessimista nem sai do lugar), e reaproveita todo o replanejamento da Fase 5. A regra do "já visto" não muda nada com o LIDAR 3D, mas com sensores fracos troca batidas por esperas (2D: 21 → 4 batidas em 100 voos). A 3 m/s houve 1 batida em 50 voos; a 2 m/s, nenhuma em 200.
- **Alternativas:** desconhecido = ocupado (seguro, mas trava sem visão ampla); custo extra no desconhecido (meio-termo, suaviza o "serrote" de velocidade; candidato a melhoria); exploração por fronteiras (para mapear tudo, não para chegar a um destino); D\* Lite (replaneja reaproveitando a busca; o A\* aqui leva poucos ms).

## ADR-026: Zerar os integradores de velocidade horizontais ao frear e ao retomar

- **Data:** 09/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 09/12/2026)
- **Decisão:** o navegador zera os integradores de velocidade em x e y quando começa a frear e quando retoma o voo depois de esperar. O de z fica.
- **Motivo:** achado no benchmark da Fase 6. Numa freada o integrador (ki = 1, ADR-013) acumulava ~1 m/s², e ao retomar esse resto empurrava o drone para o lado: 15–25 cm de erro de seguimento por segundos, o bastante para raspar numa coluna. Com a correção, 200 de 200 voos chegaram. Vale também para a Fase 5 (os testes dela continuam passando).
- **Alternativas:** anti-windup mais forte no PID (afetaria todas as fases); integrador só em regime (congelar com erro grande); tirar o ki da velocidade (o ADR-013 mostrou que ele é necessário com massa errada).

## ADR-027: Bússola contínua e marcador do destino (D15, D16)

- **Data:** 10/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026)
- **Decisão:** na fase extra o drone recebe, a cada varredura, a direção unitária 3D até o destino (azimute e elevação), nunca a distância, com ruído angular opcional. O destino tem um marcador reconhecido a até 6 m, com linha de visada livre no mundo verdadeiro; visto o marcador, o drone passa a saber a posição do destino. Detalhes em [fase6b-direcao.md](fase6b-direcao.md), seção 1.
- **Motivo:** a direção contínua é o que um rádio-farol daria, e deixa o problema solucionável e mensurável. O marcador dá um fim claro ao voo e imita um alvo visual.
- **Alternativas:** direção só na largada (o drone não sabe se já passou do destino); direção + distância (quase a Fase 6); chegar por distância conhecida (sem marcador).

## ADR-028: Meta virtual na direção, fronteiras de reserva e A\* repetido (D17)

- **Data:** 10/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026)
- **Decisão:** a cada 0,5 s um Dijkstra a partir do drone no C-space dá o custo até todas as células. A meta virtual é a célula alcançável mais distante no raio horizontal da bússola (nível do drone, ±1 se a elevação passar de 5°). Se ela estiver a menos de 1 m ou já tiver sido vista livre, a meta vira a melhor fronteira (custo + 2 m/rad × ângulo; só vizinhas de lado desconhecidas). A meta atual fica enquanto ainda serve e a nova não custar menos de 70% dela. O navegador da Fase 6 (A\* + minimum snap) leva o drone até a meta; `trocarChegada` troca a meta em voo. Detalhes em [fase6b-direcao.md](fase6b-direcao.md), seção 2.
- **Motivo:** reaproveita o A\* e o navegador já revisados. Chegou em 70 de 70 voos (e 70 de 70 com 5° de ruído na bússola), com 0–12% a mais de tempo que a Fase 6, que sabia a posição do destino.
- **Alternativas:** D\* Lite (mesmo resultado com 2 400 células, bem mais código); só fronteiras (exploraria tudo, devagar); triangular o destino com várias leituras da bússola (viraria a Fase 6).

## ADR-029: Bug de bússola como comparação

- **Data:** 10/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026, junto com a D17)
- **Decisão:** um piloto reativo sem mapa, em altura fixa: voa na direção enquanto o corredor à frente está livre, contorna com a parede à direita a 0,6 m (pelo ponto de parede mais perto) e sai quando a direção do destino fica livre e aponta para longe da parede. A página permite voar os dois juntos. Detalhes em [fase6b-direcao.md](fase6b-direcao.md), seção 3.
- **Motivo:** mostra, lado a lado, o que o mapa ganha: o Bug anda em círculo no beco em U e no labirinto (0 de 20), e é até mais rápido onde basta contornar.
- **Alternativas:** Bug2 (exige a linha largada → destino, ou seja, a posição); TangentBug (usa o alcance do sensor, mais perto do método com mapa); campos potenciais (mínimos locais parecidos).

## ADR-030: Benchmark unificado, ensaios de controle e página inicial (Fase 7)

- **Data:** 10/12/2026
- **Status:** Aceita (confirmada pelo Vitor em 10/12/2026, na revisão da Fase 7)
- **Decisão:** `src/sim/benchmark.ts` roda as quatro missões (Fases 4, 5, 6 e 6b, mais o Bug) em todos os cenários com N seeds e mede as métricas da seção 9 do escopo do mesmo jeito para todas: sucesso, tempo, distância voada, folga mínima até parede (centro do drone ao voxel, amostrada a 50 Hz) e até agente, colisões, replanejamentos e CPU por chamada do planejador. `src/sim/ensaios.ts` mede a resposta a degrau e a robustez (massa real de 60% a 140% da nominal × vento de 0 a 6 m/s), sem reajustar o controlador. O mesmo código roda em `npm run benchmark` (Node via `tsx`, escreve `docs/resultados.md`) e em `benchmark.html` (Web Worker). A página inicial vira o portfólio (vídeos de cada fase, números, arquitetura); o hello world da Fase 0 muda para `fase0.html`.
- **Motivo:** um só conjunto de métricas permite comparar fases e detectar regressões; o Worker deixa a página responsiva; rodar também na linha de comando deixa os números do README reproduzíveis.
- **Alternativas:** manter os benchmarks separados em cada página (cada um media coisas diferentes); rodar o benchmark na CI (≈ 2 min a mais por push; pode virar um teste noturno).

---

## Decisões em aberto

| #   | Decisão                       | Quando decidir | Recomendação inicial                   |
| --- | ----------------------------- | -------------- | -------------------------------------- |
| D8  | Estratégia de desvio dinâmico | Fase 5         | Decidido (08/12): ADR-020              |
| D9  | Comportamento dos obstáculos  | Fase 5         | Decidido (08/12): ADR-021              |
| D10 | Estado do drone               | Fase 2 / bônus | Perfeito no MVP (a Fase 2 segue assim) |
| D12 | Nome do projeto               | Quando quiser  | (nome provisório: `simulador-drone`)   |
| D13 | Sensor da Fase 6              | Fase 6         | Decidido (09/12): ADR-023              |
| D14 | Como tratar o desconhecido    | Fase 6         | Decidido (09/12): ADR-025              |
| D15 | Como é a direção do destino   | Fase extra     | Decidido (10/12): ADR-027              |
| D16 | Como saber que chegou         | Fase extra     | Decidido (10/12): ADR-027              |
| D17 | Busca só com a direção        | Fase extra     | Decidido (10/12): ADR-028              |
