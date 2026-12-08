# Fase 2: quadricóptero 3D

Notas de modelagem e controle da Fase 2. Código em `src/core/`, `src/physics/quadricoptero.ts`, `src/control/` e `src/sim/simulador3d.ts`; a página é `fase2.html`.

## 1. Matemática (D2: biblioteca própria)

`src/core/vec3.ts` e `src/core/quat.ts`, ~250 linhas no total. Objetos imutáveis `{x, y, z}` e `{w, x, y, z}` com funções puras (`soma`, `cross`, `mul`, `girar`…), sem classes. A 500 Hz com um drone, criar objetos novos não pesa, e o código fica parecido com o papel.

O que existe e para que serve:

| Função                  | Fórmula                          | Usada em                  |
| ----------------------- | -------------------------------- | ------------------------- |
| `mul(p, q)`             | produto de Hamilton p ⊗ q        | compor rotações           |
| `girar(q, v)`           | q ⊗ (0, v) ⊗ q\*                 | corpo → mundo             |
| `derivadaQ(q, ω_B)`     | ½ · q ⊗ (0, ω_B)                 | integrar a atitude        |
| `exp(θ)` / `log(q)`     | vetor de rotação ↔ quatérnio     | Euler semi-implícito      |
| `deEuler` / `paraEuler` | Z-Y-X: q = qz(ψ) ⊗ qy(θ) ⊗ qx(φ) | só exibição e modo ângulo |
| `deColunas(b1, b2, b3)` | matriz de rotação → q (Shepperd) | atitude desejada          |

Os testes (`tests/core/quat.test.ts`) conferem as convenções direto: `i·j = k`, 90° em torno de +z leva x em y, arfagem positiva abaixa o nariz em FLU, guinada positiva vira à esquerda.

## 2. Modelo físico

Estado (17 números): posição `p_W`, velocidade `v_W`, atitude `q_WB`, velocidade angular `ω_B` e a velocidade de cada motor `Ω_1..Ω_4` (rad/s).

```
ṗ_W = v_W
v̇_W = g_W + ( R_WB · (T_B + D_B) + F_ext_W ) / m
q̇   = ½ · q_WB ⊗ (0, ω_B)
ω̇_B = J⁻¹ · ( τ_B − ω_B × (J · ω_B) )
Ω̇_i = ( Ω_cmd,i − Ω_i ) / τ_m
```

- **Empuxo de cada hélice:** `f_i = k_F · Ω_i²`, sempre em +z do corpo. `T_B = (0, 0, Σ f_i)`.
- **Torque:** `τ_B = Σ r_i × (0, 0, f_i) + Σ (0, 0, −s_i · κ · f_i)`, com `s_i = +1` para hélice CCW e `−1` para CW. O primeiro termo é braço × força (rolagem e arfagem); o segundo é a reação do arrasto da hélice (guinada), oposta ao giro dela.
- **Termo giroscópico** `ω × Jω`: aparece porque escrevemos a equação de Euler no corpo, que gira. É ele que faz um corpo com inércias diferentes "bambolear" (teste de precessão).
- **Motor:** atraso de 1ª ordem. O comando é saturado em `[0, Ω_max]`; o empuxo leva ~τ_m para responder.
- **Arrasto:** linear no corpo, `D_B = −c ⊙ (v_B − vento_B)`. Simples, mas dá velocidade terminal e faz o vento empurrar o drone.
- **Fora do modelo** (escopo, seção 2): efeito solo, interação entre rotores, giroscópio das hélices, arrasto dependente da rotação.

Com as posições do Quad X (ADR-003, `d = L/√2`), a soma vira uma matriz:

```
┌ T  ┐   ┌  1    1    1    1 ┐ ┌f1┐
│ τx │ = │ −d   +d   +d   −d │ │f2│      M1 FD CCW · M2 TE CCW
│ τy │   │ −d   +d   −d   +d │ │f3│      M3 FE CW  · M4 TD CW
└ τz ┘   └ −κ   −κ   +κ   +κ ┘ └f4┘
```

Leitura rápida: mais empuxo na frente (M1, M3) dá `τy < 0`, que levanta o nariz (θ > 0 abaixa). Mais empuxo à esquerda (M2, M3) dá `τx > 0`, rolagem à direita. Hélices CCW mais rápidas giram o corpo no sentido horário (`τz < 0`). Os testes `forças e torques do Quad X` conferem cada linha.

### Parâmetros (D1: Crazyflie 2.0)

| Parâmetro           | Valor                                 | Origem                                                                     |
| ------------------- | ------------------------------------- | -------------------------------------------------------------------------- |
| massa               | 0,027 kg                              | Förster (2015)                                                             |
| Ixx, Iyy, Izz       | 1,395 · 1,436 · 2,173 ·10⁻⁵ kg·m²     | Förster (2015); J tratado como diagonal                                    |
| braço L             | 46 mm (centro → motor)                | Förster (2015), o mesmo da Fase 1                                          |
| κ (torque/empuxo)   | 0,005964552 m                         | ajuste linear torque × empuxo de Förster                                   |
| f_max por motor     | 0,148 N                               | o mesmo da Fase 1                                                          |
| Ω_max               | 6545 rad/s (≈ 62 500 rpm)             | rpm em que a curva de Förster dá 0,148 N                                   |
| k_F                 | f_max / Ω_max² ≈ 3,45·10⁻⁹ N/(rad/s)² | modelo só quadrático (Förster tem termos linear e constante; simplificado) |
| τ_m                 | 20 ms                                 | **estimativa**, ordem de grandeza de motores pequenos; ajustável na página |
| arrasto c (x, y, z) | 0,015 · 0,015 · 0,017 N/(m/s)         | **estimativa**: arrasto de Förster avaliado na rotação de hover            |

Os dois valores marcados como estimativa são os menos confiáveis. Eles mudam a sintonia (τ_m limita quão rápido o laço de taxa pode ser) mas não a estrutura. Bom item para validar quando houver dados.

## 3. Integração e validação

`passoRK4Quad` usa o mesmo RK4 da Fase 1 sobre o estado achatado e normaliza o quatérnio no fim. `passoSemiImplicitoQuad` atualiza `v, ω, Ω` primeiro e depois `p, q`, girando a atitude pelo mapa exponencial `q ← q ⊗ exp(ω·dt)`.

Testes em `tests/physics/quadricoptero.test.ts` (seção 9 do escopo):

| Teste                                             | Resultado                                    |
| ------------------------------------------------- | -------------------------------------------- |
| hover com empuxo = m·g                            | deriva < 1 nm em 10 s                        |
| queda livre sem motores                           | aceleração = −g; velocidade terminal = m·g/c |
| rotação livre (sem torque)                        | momento angular e energia conservados (RK4)  |
| quatérnio unitário                                | erro < 10⁻¹² após 2500 passos                |
| precessão de corpo simétrico                      | igual à solução analítica                    |
| motor                                             | 63,2% em τ_m                                 |
| **referência SciPy** (`tools/referencia_quad.py`) | diferença < 1 µm após 1 s de manobra         |
| ordem de convergência                             | RK4 ≈ 16× (4ª ordem), Euler ≈ 2× (1ª ordem)  |

A referência em Python foi escrita de forma independente (matriz de rotação e mixer como matriz, em vez das funções de `src/core`). Se as duas concordam, é pouco provável que as duas tenham o mesmo erro de sinal. Para regenerar: `python3 tools/referencia_quad.py > tests/fixtures/referencia_quad.json`.

## 4. Controle em cascata

```
alvo p ─P─► v_ref ─PI─► a_ref ─► (q_ref, T) ─P─► ω_ref ─PID─► α_ref ─► τ ─► mixer ─► Ω_cmd
         100 Hz                               250 Hz         500 Hz
```

Mesma estrutura do PX4. Cada laço devolve uma grandeza normalizada, então os ganhos não dependem da massa.

**Posição → velocidade → aceleração.** `v_ref = kp_pos ⊙ (p_ref − p)`, limitada (2 m/s na horizontal), e `a_ref = PI(v_ref − v)`. Partir o PD da Fase 1 em dois laços dá o mesmo sistema (`kp = kp_vel·kp_pos`, `kd = kp_vel`), com a vantagem de poder limitar a velocidade num deslocamento longo.

**Aceleração → atitude e empuxo** (Mellinger & Kumar, 2011). A força desejada é `F = m·(a_ref + g·ẑ)`. O eixo z do corpo tem que apontar para F, então `b3 = F/|F|`; o eixo x fica o mais perto possível do rumo ψ. A inclinação é limitada encolhendo a parte horizontal de F. O empuxo é a projeção de F no z **atual** do corpo: enquanto o drone ainda não inclinou, não adianta empurrar na direção errada.

**Atitude → taxa (D4: erro por quatérnio).**

```
q_e = q* ⊗ q_ref                    rotação que falta, vista do corpo
e   = 2 · sinal(w_e) · vetorial(q_e) ≈ ângulo · eixo
ω_ref = kp_att ⊙ e
```

Não tem gimbal lock (não passa por ângulos de Euler), escolhe o caminho curto e, para erros grandes, satura suavemente. É o que o PX4 faz. O PX4 ainda dá prioridade a rolagem/arfagem sobre a guinada quando o erro é grande; aqui o ganho de guinada só é menor (3 contra 8).

**Taxa → torque.** `α_ref = PID(ω_ref − ω)` com D sobre a medida e `τ = J·α_ref + ω × Jω`.

**Mixer** (`src/control/mixerX.ts`). As linhas da matriz da seção 2 são ortogonais, então a inversa é a transposta dividida pela norma² de cada linha. Saturação com prioridade rolagem/arfagem > empuxo total > guinada, igual ao "airmode".

### Ganhos

O laço de dentro limita o de fora. Com o motor como atraso de 1ª ordem (τ_m = 20 ms, polo em 50 rad/s), o laço de taxa com ganho `k` vira `τ_m·s² + s + k`, com `ζ = 1/(2√(k·τ_m))`. Por isso k = 40 e um D pequeno para amortecer. A partir daí, cada laço ~5× mais lento que o de dentro:

| Laço                  | Ganhos             | Banda aproximada |
| --------------------- | ------------------ | ---------------- |
| taxa (p, q)           | kp 40, kd 0,6      | ~40 rad/s        |
| taxa (r)              | kp 20              |                  |
| atitude (φ, θ / ψ)    | kp 8 / 3           | ~8 rad/s         |
| velocidade (x, y / z) | kp 3 / 4, ki 1 / 2 | ~3 rad/s         |
| posição (x, y / z)    | kp 1,2 / 1,5       | ~1,5 rad/s       |

Resultado (testes em `tests/sim/simulador3d.test.ts`): degrau de 1 m acomoda em ~1,7 s com ~1% de sobressinal; segura 20% de carga extra e vento de 2 m/s; termina a missão do quadrado.

**Por que ki > 0 aqui, ao contrário da Fase 1 (ADR-009).** Com ganhos de posição mais baixos, 20% de carga extra sem integrador deixa o drone 0,33 m abaixo do alvo (na Fase 1 eram 0,12 m). O preset "Sem integrador" mostra isso.

## 5. Modos de voo

| Modo      | Tecla | Manches viram…                              | Laços usados   |
| --------- | ----- | ------------------------------------------- | -------------- |
| Posição   | 1     | (autônomo) alvo, clique no chão ou missão   | todos          |
| Ângulo    | 2     | inclinação (±30°), taxa de guinada, empuxo  | atitude + taxa |
| Acro      | 3     | taxa angular (até 500°/s, com expo), empuxo | só taxa        |
| Desarmado | 4     | nada, motores parados                       | nenhum         |

No modo posição, um clique no chão vira o nariz para o ponto clicado (como o PX4 em missões, `MPC_YAW_MODE = 0`); se o ponto estiver a menos de 30 cm, o rumo não muda. O slider "guinada ψ" continua valendo para escolher o rumo à mão.

No acelerador, o centro é o empuxo de hover (`m·g`), não zero como num rádio real: assim dá para voar no teclado. No modo ângulo o empuxo é dividido por `cos(inclinação)` para o drone não afundar ao inclinar (ajuda que um FPV real não dá). Teclado: W/S acelerador, A/D guinada, setas arfagem e rolagem; gamepad no modo 2.

## 6. Experimentos para fazer na página

1. **Missão do quadrado:** marque "missão", troque para a câmera livre e veja o rastro arredondar nos cantos. Por quê? (dica: o laço de posição só vê o ponto atual, sem trajetória; isso é a Fase 4.)
2. **Flip no acro:** suba no modo ângulo, troque para acro (tecla 3) e segure → até o drone dar uma volta (~0,7 s). Solte e o drone fica na atitude em que parou: no acro ninguém "nivela" por você.
3. **Taxa instável:** preset "Taxa instável". O drone treme e cai. Aumente τ do motor e veja piorar: o atraso do motor é o que limita o laço de dentro.
4. **Cascata sem separação:** preset "Atitude lenta". O laço de posição pede inclinações que o de atitude não entrega a tempo.
5. **Carga e integrador:** carga extra de 30% com o preset "Sem integrador", depois volte ao padrão.
6. **Vento:** 3 m/s de vento leste. O drone se inclina contra o vento para ficar parado.
7. **Integradores:** troque RK4 por Euler semi-implícito durante um flip. A 500 Hz não muda nada visível.

Perguntas para responder sozinho: por que o drone inclina o nariz para baixo para ir para frente e depois para cima para frear? O que acontece com os quatro motores (gráfico de baixo) numa guinada pura, e por que a guinada é a primeira a saturar?
