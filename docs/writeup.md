# Um drone autônomo simulado do zero no navegador

_Write-up técnico do projeto (dezembro de 2026). Demo: <https://vitordaltro-usp.github.io/simulador-drone/> · código: este repositório._

![Fase 6: o drone atravessa um labirinto desconhecido construindo o mapa com o LIDAR](midia/fase6.gif)

## Resumo

Construí, em TypeScript e sem bibliotecas de robótica, um simulador 3D de um quadricóptero pequeno (parâmetros do Crazyflie 2.0, 27 g) que roda inteiro no navegador. O drone planeja um caminho num mapa de voxels com A\*, transforma esse caminho numa trajetória minimum snap que ele consegue voar, segue a trajetória com um controlador em cascata com feedforward, desvia de pássaros e pessoas que se movem e, sem mapa nenhum, descobre o ambiente com um LIDAR simulado. Numa fase extra, ele chega a um destino sabendo só a direção dele.

Num benchmark de 175 voos com seeds fixas (4 missões, 5 a 7 cenários cada), **todos chegaram e nenhum bateu**. O controlador tem 1,3% de sobressinal num degrau de 1 m e aguenta ±20% de erro de massa com vento de 4 m/s sem ser reajustado. Cada decisão de projeto está registrada em ADRs ([decisoes.md](decisoes.md)), e uma página interativa explica os conceitos usados ([Por dentro do simulador](https://vitordaltro-usp.github.io/simulador-drone/conceitos.html)).

## 1. Arquitetura

```
mundo verdadeiro ──► sensores ──► mapa de crença ──► planejador ──► trajetória ──► controle ──► física
      ▲                                                                                          │
      └──────────────────────── colisão (só a física vê o mundo de verdade) ◄────────────────────┘
```

Três regras guiaram o código:

- **Núcleo isolado.** `core`, `physics`, `control`, `planning`, `perception`, `world` e `sim` são TypeScript puro: sem DOM, sem Three.js e sem `Math.random`. O ESLint transforma isso em erro. Assim o mesmo código roda nas páginas, nos testes (Node) e no benchmark (Web Worker e linha de comando).
- **Determinismo.** Todo sorteio usa um RNG com seed. A mesma seed dá o mesmo voo, bit a bit, então qualquer falha do benchmark pode ser reproduzida e vista na demo.
- **Planejador honesto.** O planejador só lê o mapa de crença. Até a Fase 5 ele é uma cópia do mundo; na Fase 6 é o mapa que o LIDAR construiu, que começa vazio.

Convenções: SI, mundo ENU (z para cima), corpo FLU, quatérnios de Hamilton (w, x, y, z) do corpo para o mundo, motores na ordem do PX4 Quad X. A conversão para o y-para-cima do Three.js acontece num único arquivo do render ([convencoes.md](convencoes.md)).

## 2. Modelagem (Fases 1 e 2)

O estado tem 17 números: posição, velocidade, quatérnio, velocidade angular no corpo e a rotação dos 4 motores.

```
ṗ = v
v̇ = g + (1/m) · R(q) · (T·ẑ_B − c ⊙ v_B,rel) + F_ext/m
q̇ = ½ · q ⊗ (0, ω)
ω̇ = J⁻¹ · (τ − ω × Jω)
Ω̇ᵢ = (Ω_cmd,i − Ωᵢ) / τ_m
```

Cada motor dá empuxo `k_F·Ω²` e um torque de reação `κ·f`; o mixer X converte (T, τ) nos quatro empuxos. O motor tem atraso de primeira ordem (τ_m = 20 ms), que é o que limita a banda do controle num drone real. O arrasto é linear no corpo e usa a velocidade relativa ao vento.

A integração é RK4 a 500 Hz, com renormalização do quatérnio a cada passo (Euler semi-implícito com mapa exponencial também está implementado, para comparar). A validação é automática: hover com empuxo = m·g sem deriva, queda livre com aceleração −g, momento angular conservado sem torques, quatérnio unitário e comparação com o `solve_ivp` do SciPy para a mesma entrada ([tools/referencia_quad.py](../tools/referencia_quad.py)).

A Fase 1 fez tudo isso primeiro num drone planar 2D (y, z, φ), para entender ganhos e instabilidade num sistema pequeno.

## 3. Controle

Cascata no estilo do PX4, cada laço cerca de 5× mais lento que o de dentro:

| Laço                      | Lei                                             | Banda      |
| ------------------------- | ----------------------------------------------- | ---------- |
| posição → velocidade      | P                                               | ~1,5 rad/s |
| velocidade → aceleração   | PI (com anti-windup por integração condicional) | ~3 rad/s   |
| atitude → taxa angular    | P sobre o erro de quatérnio                     | ~8 rad/s   |
| taxa → aceleração angular | PID (D pequeno)                                 | ~40 rad/s  |

Os laços devolvem acelerações, não forças, então os ganhos não dependem da massa. A atitude desejada vem da direção do empuxo desejado e do rumo (Mellinger & Kumar, 2011), e o erro de atitude é `e = 2·sinal(w)·vet(q* ⊗ q_ref)`: sem gimbal lock e sempre pelo caminho curto.

Para voar rápido (Fase 4), a referência carrega também velocidade, aceleração, jerk e rumo. Por **planicidade diferencial**, a aceleração define a inclinação e o jerk define a taxa angular; esses termos entram como feedforward. Sem eles, o controlador só reage ao erro, fica até 2 m atrás da referência e corta quinas: num teste, bateu na parede.

## 4. Planejamento (Fases 3 e 4)

![Fase 4: trajetória minimum snap pelo labirinto](midia/fase4.gif)

- **Mapa:** grade densa de voxels de 0,5 m. Os obstáculos são inflados por uma margem de 0,15 m (o drone tem 0,07 m de raio).
- **A\* 3D** com 26 vizinhos e heurística octil, sem cortar quinas. O caminho é simplificado por linha de visada.
- **Minimum snap:** um polinômio de grau 7 por trecho, posição nos waypoints e derivadas 1 a 6 contínuas. Com as condições de contorno, isso vira um sistema linear 8M × 8M, resolvido por eliminação de Gauss (no labirinto, 136 incógnitas em poucos ms). Os testes provam a otimalidade: com um trecho, bate com a fórmula fechada; com vários, qualquer perturbação das derivadas nos waypoints aumenta o custo.
- **Alocação de tempo:** escalar todos os tempos por k não muda a forma do caminho, só divide a velocidade por k e a aceleração por k². Um chute trapezoidal, ajustes locais e uma escala global levam o limite mais apertado (3 m/s, 5 m/s², 30° de inclinação ou 75% do empuxo) exatamente ao máximo.
- **Colisão da trajetória:** a curva suave pode sair do corredor que o A\* achou. Onde isso acontece, um waypoint é inserido no meio do trecho e a trajetória é refeita.

Resultado: no labirinto, o voo ficou cerca de 40% mais rápido que o da Fase 3 (que parava em cada waypoint), com folga maior nas quinas.

## 5. Obstáculos dinâmicos (Fase 5)

Pássaros (esferas) e pessoas (cápsulas) andam entre waypoints sorteados com seed e não desviam do drone (pior caso). O drone só os conhece por um sensor de alcance com ruído, e um **rastreador α-β** estima posição e velocidade de cada um.

O navegador junta duas camadas:

1. **Replanejamento rápido:** a cada 50 ms, verifica se a trajetória atual cruza, no mesmo instante, a posição prevista de algum obstáculo (velocidade constante). Se cruza, marca no mapa de crença o "rastro futuro" dos obstáculos (até 1 s à frente, com 0,1 m de folga) e replaneja do estado atual em movimento, emendando posição, velocidade e aceleração para não dar solavanco. Cada replanejamento custa cerca de 10 ms.
2. **Camada reativa:** se o obstáculo chegou perto demais para replanejar (um pássaro surgindo de trás de uma parede), um desvio local pelo ponto de maior aproximação entra na referência, filtrado.

Se nada cabe, o drone freia e espera. Todos os 50 voos do benchmark no nível médio chegaram; a menor distância a um agente foi de 0,17 m.

## 6. Percepção e mapa desconhecido (Fases 6 e 6b)

![Fase extra: a meta virtual (verde) contra o Bug de bússola (vermelho) num beco em U](midia/fase6b.gif)

- **LIDAR 3D** de 16 canais × 120 feixes, 6 m de alcance, ruído de 2 cm, por raycasting exato na grade (Amanatides & Woo).
- **Mapa de ocupação com log-odds:** cada feixe soma evidência de "livre" nas células atravessadas e de "ocupado" na célula onde termina (`ln(0,7/0,3) ≈ +0,85`), com o modelo inverso ajustado ao ruído do sensor.
- **Desconhecido = livre, mas só entra no que já viu:** o planejador é otimista (assume que o desconhecido é livre e replaneja quando uma parede aparece), mas o drone só avança por células que o LIDAR já viu livres. A velocidade cai para 2 m/s, para que ele pare em 0,4 m, bem dentro do alcance do sensor.

Na **fase extra**, o drone sabe só a direção do destino (uma bússola) e reconhece um marcador a até 6 m. A cada 0,5 s ele escolhe uma **meta virtual**: a célula alcançável mais distante ao longo da direção da bússola, por Dijkstra no mapa de crença. Quando essa direção é um beco já visto, ele vai para a **fronteira** (borda entre visto e desconhecido) mais barata e mais alinhada. Uma regra de compromisso evita ir e voltar perto de obstáculos. O Bug de bússola clássico, que não tem memória, voa junto para comparar: ele chega em 5 dos 7 cenários, mas fica preso para sempre no beco em U e no labirinto. A meta virtual chega em todos.

## 7. Resultados

Benchmark completo em [resultados.md](resultados.md) (e ao vivo em [benchmark.html](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html)). Resumo, 10 seeds por cenário:

| Missão                        | Voos | Chegaram | Colisões | Pior folga de parede |
| ----------------------------- | ---- | -------- | -------- | -------------------- |
| Mapa conhecido (Fase 4)       | 5    | 5        | 0        | 0,23 m               |
| Obstáculos dinâmicos (Fase 5) | 50   | 50       | 0        | 0,14 m               |
| Mapa desconhecido (Fase 6)    | 50   | 50       | 0        | 0,11 m               |
| Só a direção (Fase 6b)        | 70   | 70       | 0        | 0,11 m               |
| Bug de bússola (comparação)   | 70   | 50       | 0        | 0,14 m               |

Controle (sem reajuste): degrau de 1 m com 1,3% de sobressinal, subida de 1,15 s e acomodação (±5 cm) em 1,74 s. Com massa real entre 80% e 120% da nominal e vento de até 4 m/s, o voo da Fase 4 no labirinto sempre chega, com erro RMS de 2 a 10 cm.

## 8. Limitações (o que eu mudaria num drone de verdade)

- **Estado perfeito.** O controlador lê o estado verdadeiro (decisão D10). Num drone real haveria IMU, barômetro e fluxo óptico com ruído e um estimador (EKF). É a maior distância entre o simulador e a realidade.
- **Robustez limitada pelo anti-windup.** O integrador de velocidade é limitado a 2 m/s² na horizontal e 3 m/s² na vertical. Com massa 40% diferente da nominal ou vento de 6 m/s, sobra um erro que ele não apaga, e o seguidor, que só começa a trajetória a menos de 10 cm do ponto inicial, fica esperando para sempre. Falta um tempo limite nessa espera.
- **Folga abaixo da margem nas fases com mapa desconhecido.** A margem planejada é de 0,15 m; o pior caso medido foi 0,11 m (o drone ainda passa a 4 cm de encostar). Vem do erro de seguimento em curvas apertadas e da tolerância de meia margem que o replanejamento aceita perto do ponto de partida.
- **Física simplificada:** sem efeito solo, sem rajadas, sem modelo de impacto (o drone congela ao bater) e arrasto linear com coeficientes estimados.
- **Mapa denso:** a grade de 0,5 m serve para arenas de 10 m; para ambientes grandes, uma octree.

## 9. O que aprendi

- Começar pelo 2D valeu a pena: ver o drone ficar instável de propósito com um ganho alto ensina mais do que qualquer tabela.
- O laço de dentro manda: o atraso do motor define até onde o controle de taxa pode ir, e a partir daí cada laço precisa ser bem mais lento que o de dentro.
- Trajetória boa sem feedforward não adianta: a maior melhoria da Fase 4 não foi a curva, foi o controle saber a aceleração que vem pela frente.
- Determinismo é uma ferramenta de depuração: toda falha do benchmark vira uma seed que dá para assistir.
- Registrar decisões (ADRs) e medir (benchmark) mudou a conversa de "parece que funciona" para "funciona em 175 de 175, e aqui está onde quebra".

## Referências

- Mellinger, D. & Kumar, V. (2011). _Minimum snap trajectory generation and control for quadrotors._ ICRA.
- Richter, C., Bry, A. & Roy, N. (2016). _Polynomial trajectory planning for aggressive quadrotor flight in dense indoor environments._ ISRR.
- Lee, T., Leok, M. & McClamroch, N. H. (2010). _Geometric tracking control of a quadrotor UAV on SE(3)._ CDC.
- Förster, J. (2015). _System identification of the Crazyflie 2.0 nano quadrocopter._ ETH Zürich.
- Amanatides, J. & Woo, A. (1987). _A fast voxel traversal algorithm for ray tracing._ Eurographics.
- Thrun, S., Burgard, W. & Fox, D. (2005). _Probabilistic Robotics_, cap. 9 (mapas de ocupação).
- Lumelsky, V. & Stepanov, A. (1987). _Path-planning strategies for a point mobile automaton moving amidst unknown obstacles of arbitrary shape._ Algorithmica.
- PX4 Autopilot, documentação do controlador multicóptero.
