# Fase 5: obstáculos dinâmicos

Notas da Fase 5. Código em `src/world/agentes.ts` (pássaros e pessoas), `src/perception/` (sensor e rastreador), `src/planning/obstaculosDinamicos.ts` (marcação, conflito, camada reativa) e `src/sim/` (navegador e episódio); a página é `fase5.html`.

Roteiro de revisão sugerido, do mais importante ao menos:

1. `src/sim/navegadorDinamico.ts`: a máquina de estados que decide quando replanejar, frear e esperar (o "cérebro" da fase)
2. `src/planning/obstaculosDinamicos.ts`: marcação do rastro futuro, conflito no tempo, CPA e desvio seguro
3. `src/perception/rastreador.ts`: filtro α-β e previsão (≈ 60 linhas de código)
4. `src/perception/sensorAlcance.ts` e `src/world/agentes.ts`: o "mundo" e o sensor
5. Mudanças nas Fases 3 e 4: `gerarTrajetoria` aceita largada em movimento (`trajetoria.ts`), a alocação de tempo se adapta a isso (`limitesTrajetoria.ts`), o seguidor limita a guinada e aceita um desvio (`seguidorTrajetoria.ts`) e a eliminação de Gauss aproveita a banda (`linalg.ts`)
6. `src/sim/episodioDinamico.ts`: a cola (relógios, colisão com agentes, "gerar surpresa")
7. Testes: `tests/planning/obstaculosDinamicos.test.ts`, `tests/perception/sensor.test.ts`, `tests/world/agentes.test.ts`, `tests/sim/fase5.test.ts`

## 1. O que muda em relação à Fase 4

Até a Fase 4, o mundo era parado e o drone conhecia tudo: planejava uma vez e seguia. Agora há coisas que se movem e que o drone só conhece pelo sensor. O fluxo de informação respeita a regra da arquitetura (o planejador lê só a crença):

```
agentes (mundo) ──► sensor ──► rastreador ──► navegador ──► seguidor ──► cascata
   │ 100 Hz           20 Hz       α-β          replaneja?     100 Hz
   └────────────► colisão drone × agentes (física, 500 Hz) ◄──┘
```

O navegador roda a 20 Hz, no ritmo do sensor. A física continua a 500 Hz.

## 2. Os obstáculos (D9, ADR-021)

| Tipo    | Forma                                   | Onde                     | Velocidade (fácil / médio / difícil) |
| ------- | --------------------------------------- | ------------------------ | ------------------------------------ |
| pássaro | esfera de 15 cm de raio (asas abertas)  | voando entre 0,6 e 2,4 m | 0,4–0,8 / 0,6–1,2 / 0,8–1,6 m/s      |
| pessoa  | cápsula de 25 cm de raio × 1,70 m de pé | no chão                  | 0,3–0,7 / 0,4–1,0 / 0,5–1,2 m/s      |

Quantidade: fácil 2 pássaros + 1 pessoa, médio 4 + 2, difícil 7 + 4.

Movimento: **waypoints aleatórios com seed**. Cada agente sorteia um destino livre (o caminho reto até lá não encosta em parede), vai em linha reta com uma velocidade sorteada, às vezes para um pouco, e sorteia outro. Eles não desviam do drone (o pior caso para quem desvia) e não escolhem destinos a menos de 1,2 m da largada ou da chegada (senão uma pessoa parada em cima da chegada tornaria a missão impossível). Mesma seed = mesmo episódio, sempre: dá para rever qualquer falha.

As formas são **cápsulas verticais** (um segmento vertical "engordado"). A vantagem: a distância de um ponto ou de uma caixa até elas se separa em um pedaço horizontal e um vertical, e a conta fica exata e barata (`world/geometria.ts`).

"Gerar surpresa" (tecla S) cria um pássaro a ~3 m mirando onde o drone vai estar daqui a ~2 s, pela trajetória planejada.

## 3. Sensor e previsão (ADR-022)

**Sensor** (`sensorAlcance.ts`): a cada 50 ms, vê todo agente a até 5 m (da superfície) com linha de visada livre (o raio do drone até o eixo do agente não atravessa voxel). Entrega posição (com ruído gaussiano opcional), tipo e id. Duas simplificações, que caem na Fase 6 com o LIDAR: o sensor já classifica o objeto, e a associação de dados é perfeita (o id diz quem é quem).

**Rastreador α-β** (`rastreador.ts`): o sensor mede posição; para prever, precisamos da velocidade. A cada medida:

```
previsão:   p̂⁻ = p̂ + v̂·Δt
resíduo:    r  = medida − p̂⁻
correção:   p̂  = p̂⁻ + α·r          α = 0,7
            v̂  = v̂ + (β/Δt)·r      β = 0,4
```

É o filtro de Kalman de velocidade constante com ganhos fixos (o regime permanente dele). Na segunda medida, a velocidade é a diferença finita. Sem ruído, numa reta, a estimativa é exata (teste); numa curva de 90°, o erro cai abaixo de 0,15 m/s em 8 leituras (0,4 s). Pessoas têm velocidade vertical zero por definição. Uma trilha sem medida continua sendo prevista por 1 s e depois é esquecida.

**Previsão:** velocidade constante, p(t) = p̂ + v̂·(t − t_medida). Combina com o movimento dos agentes (retas por trechos); erra quando eles viram ou param.

## 4. Desvio: replanejamento rápido + camada reativa (D8, ADR-020)

### 4.1 Quando replanejar: conflito no tempo

A cada ciclo, para t de agora até 1,5 s à frente (passo de 50 ms), compara a posição **planejada** do drone em t com a cápsula **prevista** de cada obstáculo no mesmo t. Se ficarem a menos de 0,2 m (centro do drone → superfície), há conflito e o drone replaneja (no máximo a cada 0,25 s). Comparar no tempo, e não só no espaço, evita replanejar por causa de quem cruza o caminho antes ou depois do drone passar. Com obstáculos à vista, também replaneja a cada 1,5 s, para aproveitar caminhos que abriram.

### 4.2 Como replanejar: marcar o rastro futuro no mapa de crença

O A\* da Fase 3 não sabe nada de tempo. Em vez de mudá-lo, o navegador **escreve no mapa de crença** os voxels que cada obstáculo vai varrer no próximo 1 s (amostrado a cada 0,1 s, com folga de 0,1 m). Para o A\*, isso é parede; a inflação de 0,15 m vem por cima. É conservador (bloqueia o rastro inteiro, não só onde o obstáculo vai estar quando o drone passar), mas é simples e reaproveita tudo.

Três detalhes que os testes de benchmark mostraram necessários:

- **Bolha em volta do drone:** se um obstáculo vem na direção do drone, o rastro futuro cobre o próprio drone e o A\* diria "largada bloqueada". Então o rastro futuro não é marcado a menos de 0,4 m do drone. Mas onde o obstáculo está **agora** é sempre marcado (senão o caminho atravessava um pássaro parado bem ao lado).
- **Largada fora do C-space:** depois de um desvio, o drone pode estar dentro da margem de uma parede. O A\* então parte da célula vizinha livre mais próxima que ele alcança em linha reta, e os primeiros 0,6 m da trajetória podem usar meia margem (0,075 m, ainda maior que o raio do drone).
- **Largada em movimento:** a trajetória nova começa da posição, velocidade e aceleração **da referência atual** (seção 5), então emenda suave na antiga.

Se não acha caminho (ou a trajetória suave não cabe), o drone **freia** até o ponto de parada (v²/2a à frente, se livre), **espera** parado e tenta de novo a cada 0,5 s. Só desiste ("sem caminho") se nem o mapa estático tiver caminho.

### 4.3 Camada reativa

Para o que muda mais rápido do que o replanejamento acompanha:

- **Seguindo uma trajetória:** se há conflito a menos de 1,5 s, empurra a referência para longe do eixo do obstáculo no instante do conflito, proporcional ao quanto invade 0,35 m (ganho 1,5, até 0,8 m). O desvio entra filtrado (constante de tempo 0,15 s).
- **Parado (freando ou esperando):** usa o ponto de maior aproximação (CPA) com a velocidade atual:

```
r(t) = r₀ + w·t       r₀ = drone − eixo do obstáculo,   w = v_drone − v_obstáculo
t* = −(r₀·w)/|w|²     (limitado a [0; 1,5 s])
fuga na direção de r(t*), a separação na maior aproximação
```

Parado, o desvio é medido a partir de onde o drone **está** e vira o novo ponto de espera, com o tamanho máximo: o drone vai se afastando enquanto a ameaça continuar. (Com um desvio fixo em relação ao ponto antigo, a pessoa simplesmente alcançava o drone.)

Em qualquer modo, `desvioSeguro` garante que o desvio não entra numa parede: tenta a direção pedida, depois girada ±45° e ±90° no plano (encostado numa parede, fugir de lado ainda afasta), depois para cima (passar por cima de uma pessoa), cada uma com o tamanho cheio, metade e um quarto.

Por que usar a trajetória no modo "seguindo" e não o CPA: o CPA supõe que o drone segue reto, e numa curva isso dá alarme falso (no benchmark, um desses alarmes puxou o drone contra a parede de uma passagem).

## 5. Mudanças nas fases anteriores

- **Trajetória com largada em movimento** (`gerarTrajetoria(…, inicio)`): as equações da largada deixam de ser "derivadas 1…r−1 = 0" e passam a ser "= velocidade, aceleração, jerk dados" (em τ, multiplicadas por T₀ᵈ). O jerk inicial é zerado de propósito: herdar o jerk de uma curva fechada fazia o polinômio "embalar" e o ajuste de tempo divergir.
- **Alocação de tempo:** com a velocidade inicial fixa, esticar o tempo não é mais uma escala exata (o caminho muda). A escala global vira um laço com passos de no máximo ±50%, e o ajuste final tem um teto de tentativas.
- **Eliminação de Gauss em banda** (`linalg.ts`): cada equação só envolve um ou dois trechos vizinhos, então a matriz é quase toda zero longe da diagonal. Medindo a largura da banda e só percorrendo essa faixa, o custo cai de O(n³) para O(n·banda²), o que importa quando se replaneja várias vezes por segundo. (A versão antiga também estourava a pilha com sistemas grandes, por espalhar a matriz inteira num `Math.max(...)`.)
- **Guinada limitada a 1,5 rad/s** (`seguidorTrajetoria.ts`, vale também para a Fase 4): quando o replanejamento manda o drone dar ré, o rumo pularia 180°. Com um erro de guinada tão grande, o erro de atitude por quatérnio (D4) mistura os eixos, a inclinação sai errada e o drone sai da trajetória (foi a causa de três batidas em parede no benchmark). Ao replanejar, o rumo inicial é o atual.

## 6. Resultados

Benchmark: 5 cenários prontos × 3 níveis × 30 seeds = **450 voos por variação**, sensor de 5 m sem ruído, limites padrão (3 m/s). Reproduzível pela página (pasta Benchmark) ou por seed.

| Variação                                 | Chegou          | Bateu em agente | Bateu em parede | Outros |
| ---------------------------------------- | --------------- | --------------- | --------------- | ------ |
| **Padrão (replanejamento + reativa)**    | **446 (99,1%)** | 3               | 1               | 0      |
| Sem camada reativa                       | 438 (97,3%)     | 12              | 0               | 0      |
| Ruído de 5 cm no sensor                  | 432 (96,0%)     | 12              | 6               | 0      |
| Sensor de 2 m                            | 438 (97,3%)     | 9               | 3               | 0      |
| Padrão + surpresa a cada 4 s             | 404 (89,8%)     | 37              | 8               | 1      |
| Sem camada reativa + surpresa a cada 4 s | 348 (77,3%)     | 96              | 6               | 0      |

Tempo médio até a chegada (padrão): de 6,7 s (Vazio) a ~14 s (Labirinto, Parede), contra 4,7–9,2 s da Fase 4 sem obstáculos. São 3 a 8 replanejamentos por voo.

Leituras:

- **"Pronto quando" atendido:** com obstáculos aleatórios, o drone chega em 99% dos voos.
- **A camada reativa vale a pena:** sem ela, as batidas em agentes quadruplicam (3 → 12); com surpresas, mais que dobram (37 → 96). O replanejamento sozinho já resolve a maioria, porque o rastro marcado tira o caminho da frente cedo.
- **Ruído de 5 cm** pesa mais do que parece: a velocidade estimada fica ruidosa (β/Δt = 8 multiplica o resíduo), a previsão de 1 s erra dezenas de centímetros e o drone replaneja mais e passa mais perto.
- **Surpresa a cada 4 s** é de propósito exagerada (pássaros mirando o drone o tempo todo). Mesmo assim, 9 em cada 10 voos chegam.

### Falhas entendidas

As 4 falhas da variação padrão, revistas pela seed:

1. **Quina cega** (difícil, Labirinto, seed 23): uma pessoa a 1 m/s sai de trás de uma parede quando já está a ~1 m do drone, que vem a 2 m/s. O sensor precisa de linha de visada; com 0,8 s de aviso, não dá para frear nem desviar num corredor de 1 m. Um piloto humano também bateria. Mitigação possível: andar mais devagar perto de quinas cegas.
2. **Encurralado** (médio, Labirinto, seed 27; difícil, Floresta, seed 12): o drone freia e fica parado num canto, e um pássaro vem na direção dele. A fuga pelos lados está bloqueada pela parede e o desvio para cima não é suficiente a tempo. O replanejamento falha com "largada bloqueada" porque o obstáculo já está colado no drone.
3. **Parede depois de esperar** (difícil, Labirinto, seed 24): o drone esperou (uma pessoa perto da chegada) e, ao retomar, a trajetória nova passou rente à face de uma parede, usando a meia margem perto da largada (8 cm de folga); o erro de seguimento da arrancada (8 cm) encostou. É o preço da tolerância da seção 4.2.

## 7. Limitações e o que fica para depois

- **Sensor "perfeito demais":** classifica e identifica cada objeto. Com o LIDAR (Fase 6), vai ser preciso agrupar pontos e associar medidas a trilhas.
- **Previsão de velocidade constante:** não antecipa curvas nem paradas. Previsões por intenção (o agente vai para um destino) ou com incerteza crescente (cone em vez de linha) são o próximo passo natural.
- **Marcação conservadora:** bloquear o rastro inteiro fecha corredores que estariam livres na hora em que o drone passasse. Um A\* no espaço-tempo (ou o MPC, alternativa do D8) resolveria isso, a um custo bem maior.
- **Quinas cegas:** o drone não sabe que não está vendo. Uma política de "velocidade segura para o que eu enxergo" (distância livre visível ≥ distância de frenagem) tiraria a falha 1.
- **O controle de atitude mistura guinada e inclinação** quando o erro de guinada é grande (ver seção 5). Limitar a taxa de guinada resolve na prática; separar o erro em "inclinação primeiro, guinada depois" (atitude reduzida, como no PX4) seria a correção na raiz.
- **_Boids_** (D9, segunda parte da recomendação): bando de pássaros com coesão e separação, como um nível extra.
