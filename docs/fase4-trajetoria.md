# Fase 4: trajetória suave e voo rápido

Notas da Fase 4. Código em `src/planning/` (trajetória, limites, correção de colisão), `src/control/cascata3d.ts` (feedforward) e `src/sim/` (seguidor e navegação); a página é `fase4.html`.

Roteiro de revisão sugerido, do mais importante ao menos:

1. `src/planning/trajetoria.ts`: o sistema linear do minimum snap (≈ 250 linhas, metade comentário)
2. `src/control/cascata3d.ts`: `taxaDePlanicidade` e `aceleracaoArrasto` (o resto do arquivo é da Fase 2)
3. `src/planning/limitesTrajetoria.ts`: alocação de tempo
4. `src/planning/trajetoriaSegura.ts`: subdivisão e correção de colisão
5. `src/sim/seguidorTrajetoria.ts` e `iniciarVooSuave` em `src/sim/navegacao.ts`: a cola
6. `src/core/linalg.ts`: eliminação de Gauss (D2: matemática própria)
7. `tests/planning/trajetoria.test.ts`, `limitesTrajetoria.test.ts`, `trajetoriaSegura.test.ts`, `tests/control/planicidade.test.ts`, `tests/sim/navegacaoSuave.test.ts`

## 1. O que muda em relação à Fase 3

Na Fase 3 o drone para em cada waypoint: é seguro (anda quase em cima da reta que o A\* garantiu), mas lento, e a referência "pula" de um ponto para o outro. Na Fase 4 a referência é uma **curva no tempo**, p(t), que passa pelos waypoints sem parar, e o controlador recebe junto a velocidade, a aceleração e o jerk dessa curva.

```
A* → linha de visada → waypoints ─► subdividir ─► minimum snap ─► limites ─► colisão? ─► seguidor ─► cascata
                                                  (sistema linear) (tempos)   (insere)    (100 Hz)    (+ feedforward)
```

Tudo continua usando só o mapa de crença.

## 2. Minimum snap (D7, ADR-017)

Queremos p(t) passando pelos waypoints w₀…w_M nos instantes t₀ < t₁ < … < t_M, começando e terminando parado, que minimize

```
J = ∫ ‖p⁽⁴⁾(t)‖² dt        (snap = 4ª derivada; r = 4)
```

Por que o snap: pela planicidade diferencial (seção 4), a aceleração define a inclinação, o jerk define a taxa angular e o snap define a aceleração angular, ou seja, o torque. Minimizar o snap é minimizar quanto os motores precisam variar o torque. O minimum jerk (r = 3) também está implementado, para comparar.

**A solução é linear.** A equação de Euler–Lagrange do problema é p⁽²ʳ⁾ = 0 em cada trecho, então a solução ótima é um polinômio de grau 2r − 1 = 7 por trecho, e nos waypoints do meio as derivadas 1…2r − 2 = 6 são contínuas (as condições "naturais" de quem não fixa essas derivadas). Contando equações para M trechos de 8 coeficientes:

| Onde                  | Equações                                         | Quantas     |
| --------------------- | ------------------------------------------------ | ----------- |
| largada               | posição; velocidade = aceleração = jerk = 0      | 4           |
| chegada               | idem                                             | 4           |
| cada waypoint do meio | posição dos dois lados + continuidade da 1ª à 6ª | 8 × (M − 1) |
| **total**             |                                                  | **8M** ✓    |

Um sistema 8M × 8M, resolvido por eliminação de Gauss com pivotamento (`resolverLinear`), uma vez para os três eixos. No labirinto (17 trechos, 136 incógnitas) leva poucos ms. É a mesma solução da formulação QP de Mellinger & Kumar (2011) e da forma "sem restrições" de Richter et al. (2016), só que sem otimizador.

Cada trecho usa tempo normalizado τ = (t − tᵢ)/Tᵢ ∈ [0, 1]: os coeficientes ficam na escala dos metros e a d-ésima derivada em t é (1/Tᵢ)ᵈ vezes a derivada em τ.

**Como os testes garantem que é ótima:** (a) com um trecho só, bate com as fórmulas fechadas 35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷ (snap) e 10τ³ − 15τ⁴ + 6τ⁵ (jerk); (b) monta-se a mesma trajetória por outro caminho (polinômios de Hermite por trecho, dadas as derivadas nos waypoints) e verifica-se que mexer em qualquer derivada de um waypoint do meio, para mais ou para menos, sempre aumenta J, e por igual (gradiente nulo).

## 3. Alocação de tempo e limites físicos (ADR-018)

O sistema da seção 2 precisa das durações Tᵢ. A observação central: **multiplicar todos os tempos por k não muda o caminho**, só a velocidade (÷ k), a aceleração (÷ k²) e o jerk (÷ k³); os coeficientes em τ nem mudam. O algoritmo (`trajetoriaNosLimites`):

1. **Chute inicial:** cada trecho como reta com perfil trapezoidal (acelera, cruza a vMax, freia).
2. **Ajuste local (8 rodadas):** cada trecho mede os próprios picos e ganha ou perde tempo (raiz do fator, no máximo ±50% por rodada, porque mexer num trecho muda os vizinhos).
3. **Escala global:** k = max(v_pico/vMax, √(a_pico/aMax)) leva o limite mais apertado exatamente ao máximo.
4. **Empuxo e inclinação:** o drone precisa gerar a + g·ẑ. Inclinação = ângulo desse vetor com a vertical; empuxo por massa = a norma dele. Como a gravidade não escala com k, aqui o ajuste é aos poucos (k × 1,03 até caber).

**Subdivisão:** um polinômio só por trecho não tem velocidade de cruzeiro (num trecho longo o pico fica ≈ 2,2× a média). Por isso segmentos maiores que 1 m são divididos em partes iguais antes (`subdividir`); os pontos novos ficam na reta, que é livre.

Limites padrão (`LIMITES_TRAJETORIA_PADRAO`): 3 m/s, 5 m/s², 30° de inclinação, 75% do empuxo máximo (o resto fica para o controlador corrigir). A página tem os perfis "Passeio", "Padrão" e "FPV" (5 m/s, 8 m/s², 45°). O controlador recebe limites um pouco acima dos da trajetória (`limitesControleParaTrajetoria`), para a saturação não comer a correção.

## 4. Feedforward por planicidade diferencial (ADR-019)

O quadricóptero é "diferencialmente plano" (Mellinger & Kumar 2011): conhecendo p(t) e ψ(t) e suas derivadas, dá para calcular todo o estado e as entradas. O controle usa isso em três lugares:

| O quê              | De onde                           | Entra em                        |
| ------------------ | --------------------------------- | ------------------------------- |
| velocidade         | ṗ(t)                              | laço de posição (já existia)    |
| aceleração         | p̈(t)                              | laço de velocidade (já existia) |
| arrasto compensado | c ⊙ v_B / m (modelo nominal)      | laço de velocidade (novo)       |
| taxa angular p, q  | jerk (fórmula abaixo)             | laço de atitude (novo)          |
| taxa de guinada r  | ψ̇ = (vₓa_y − v_ya_x)/(vₓ² + v_y²) | laço de atitude (novo)          |

Taxa a partir do jerk: o empuxo por massa é a_T·b₃ = a + g·ẑ. Derivando, j = ȧ_T·b₃ + a_T·(ω × b₃). A parte de j perpendicular a b₃ só pode vir da rotação:

```
h_ω = (j − (b₃·j)·b₃) / a_T = ω × b₃ = q·b₁ − p·b₂     ⇒   p = −h_ω·b₂,  q = h_ω·b₁
```

O teste compara isso com a derivada numérica da atitude desejada ao longo de uma trajetória (bate até a 3ª casa).

O **arrasto** foi uma surpresa útil: sem compensação, o arrasto linear do Crazyflie (0,015 N/(m/s) ÷ 0,027 kg ≈ 0,56 s⁻¹, ou seja ≈ 1,4 m/s² de freio a 2,5 m/s) deixava o drone ~20 cm atrás da referência o tempo todo, esperando o integrador. Com a compensação o erro caiu para ~4 cm. Atenção: o controlador usa o modelo nominal (`parametrosControle`); se o arrasto real for diferente, o integrador cobre a diferença.

**Guinada:** o nariz segue a velocidade horizontal (estilo FPV); abaixo de 0,3 m/s o rumo fica parado. Na decolagem o drone já vira para a primeira direção do voo.

## 5. Colisão da trajetória e correção

A trajetória suave "abre" as curvas: passa pelo waypoint ainda andando e, logo depois, sai alguns centímetros para fora (≈ 0,3 m a 3 m/s numa curva de 90°). `trechosEmColisao` amostra a trajetória a cada 20 ms e testa cada pedacinho com a mesma regra da linha de visada (segmento × voxel engordado pela margem, chão incluído). Se o trecho i bate, um waypoint é inserido no meio do segmento reto i e tudo é recalculado (Richter et al. 2016, seção 5). Cada ponto novo "puxa" a curva para a reta, que é livre; no limite, a trajetória vira a linha poligonal. Até 10 rodadas; se ainda bater, o resultado vem marcado `colide: true` e a página avisa.

Com a subdivisão de 1 m, os cenários prontos já não precisam de correção (os pontos extras na reta seguram a curva). O teste `trajetoriaSegura.test.ts` usa uma curva em L com um pilar do lado de fora para exercitar a correção.

## 6. Resultados (cenários prontos, limites padrão)

Tempo até o fim da trajetória (inclui ~1,2 s de decolagem), erro máximo de seguimento (depois de 0,5 s de trajetória) e menor distância do centro do drone a um bloco:

| Cenário             | Parando (Fase 3) | Suave, snap | Erro máx. | Folga mín. (Fase 3 → 4) | Suave sem feedforward    |
| ------------------- | ---------------- | ----------- | --------- | ----------------------- | ------------------------ |
| Labirinto           | 15,7 s           | 9,2 s       | 4 cm      | 0,18 → 0,23 m           | erro 2,0 m, folga 0,11 m |
| Parede com passagem | 11,8 s           | 8,2 s       | 5 cm      | 0,31 → 0,28 m           | **bate** (erro 2,5 m)    |
| Janela no alto      | 8,9 s            | 6,1 s       | 4 cm      | 0,24 → 0,25 m           | erro 2,1 m, folga 0,14 m |
| Floresta de colunas | 11,7 s           | 7,2 s       | 6 cm      | 0,25 → 0,25 m           | erro 2,2 m               |
| Vazio               | 5,7 s            | 4,7 s       | 5 cm      | —                       | erro 2,3 m               |

Picos em todos: ≈ 2,6–3,0 m/s e 5,0 m/s² (encostando no limite de aceleração), inclinação < 30°.

Leituras:

- **~40% mais rápido** no labirinto, e a folga mínima até aumentou: parando, o drone passava rente às quinas por sobressinal; com a trajetória ele segue a curva planejada a 4 cm.
- **Sem feedforward não funciona**: a referência corre na frente e o controlador de posição, que só vê o erro, fica 2 m atrás cortando caminho (bateu na parede). É o motivo de a Fase 4 mexer no controle.
- **Snap × jerk**: com os mesmos limites, o minimum jerk termina ~0,3 s antes (a curva de jerk "arranca" mais rápido), mas a aceleração dele tem quinas suaves a menos (só a 4ª derivada é contínua, contra a 6ª do snap). Para o Crazyflie simulado a diferença no seguimento é pequena; fica a opção na página para comparar.

## 7. Limitações e o que fica para depois

- Alocação de tempo heurística (não é a ótima de Richter et al., que otimiza tempo + snap juntos). O ajuste local às vezes não converge bem, e limites maiores nem sempre dão trajetória mais curta.
- A correção de colisão só aproxima a curva da reta; não tenta usar o espaço livre (corredores seguros, Liu et al. 2017).
- O drone começa e termina parado; para replanejar em voo (Fase 5) vai ser preciso aceitar velocidade/aceleração iniciais (as primitivas de Mueller, D7 alternativa, servem bem para isso).
- Limite de taxa angular e de jerk não são verificados (os de velocidade, aceleração, empuxo e inclinação são).
