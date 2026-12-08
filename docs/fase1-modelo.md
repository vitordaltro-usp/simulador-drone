# Fase 1: quadricóptero planar

Notas de modelagem e controle da Fase 1. O código correspondente está em `src/physics/`, `src/control/` e `src/sim/`; a página é `fase1.html`.

## 1. Modelo

O drone vive no plano y-z do mundo (ENU) e só gira em torno de x. Estado:

| Símbolo | Código  | Significado                      | Unidade |
| ------- | ------- | -------------------------------- | ------- |
| y       | `y`     | posição horizontal (norte)       | m       |
| z       | `z`     | altura                           | m       |
| φ       | `phi`   | rolagem, mão direita em torno +x | rad     |
| ẏ, ż    | `vy,vz` | velocidades                      | m/s     |
| φ̇       | `omega` | velocidade angular               | rad/s   |

> O escopo chama o ângulo de θ; aqui ele é φ porque, nas nossas convenções (FLU), girar no plano y-z é **rolagem** em torno de x. Assim o código da Fase 2 reaproveita os mesmos nomes.

Com φ > 0, o eixo z do corpo tomba para −y. Logo o empuxo, que aponta em +z do corpo, vale no mundo:

```
empuxo_W = F · (−sin φ, cos φ)
```

Dois rotores, um de cada lado, a uma distância `braco` do centro: o **esquerdo** em +y_B e o **direito** em −y_B. No quad X real (ADR-003), o lado esquerdo são M2 + M3 e o direito M1 + M4. As equações de Newton-Euler:

```
m · ÿ = −F · sin φ
m · z̈ =  F · cos φ − m · g
I · φ̈ =  M

F = f_esq + f_dir
M = braco · (f_esq − f_dir)      (r × f com r = (0, ±braco, 0) e f = (0, 0, f))
```

Cada rotor só empurra, e até um limite: `0 ≤ f ≤ f_max`. O chão (z = 0) é um contato simples: o drone para ali, nivelado.

### Parâmetros (D1: Crazyflie 2.0)

| Parâmetro   | Valor                | Origem                                                  |
| ----------- | -------------------- | ------------------------------------------------------- |
| massa       | 0,027 kg             | Förster (2015)                                          |
| Ixx         | 1,395·10⁻⁵ kg·m²     | Förster (2015)                                          |
| braço       | 0,046 / √2 ≈ 3,3 cm  | centro → motor de 46 mm; no X o braço de rolagem é L/√2 |
| empuxo máx. | 2 × 0,148 N por lado | curva PWM → rpm → empuxo de Förster, com PWM máximo     |

Valores de Förster como citados em Luis & Le Ny (2016), [arXiv:1608.05786](https://arxiv.org/abs/1608.05786). Relação empuxo/peso ≈ 2,2.

## 2. Integradores (D3)

`src/physics/integradores.ts` tem os dois, escolhidos na interface:

- **Euler semi-implícito:** `v ← v + a·dt`, depois `q ← q + v_novo·dt`. 1ª ordem, barato, não "inventa energia" como o Euler comum.
- **RK4:** quatro avaliações da derivada por passo. 4ª ordem.

O teste `RK4 converge com 4ª ordem…` mede isso: dividir o dt por 2 divide o erro do RK4 por ~16 e o do Euler por ~2. Com dt = 2 ms, os dois dão trajetórias visualmente iguais; a diferença aparece com dt grande. RK4 é o padrão.

## 3. Laço de simulação

`src/sim/simuladorPlanar.ts`, passo fixo e várias taxas:

| Camada          | Taxa   |
| --------------- | ------ |
| física          | 500 Hz |
| laço de ângulo  | 250 Hz |
| laço de posição | 100 Hz |

O navegador chama a simulação a ~60 Hz com intervalos irregulares; `src/sim/relogio.ts` acumula o tempo e executa só passos inteiros (Fiedler, "Fix Your Timestep!"), limitando o acúmulo a 0,1 s quando a aba volta do segundo plano.

O simulador tem dois conjuntos de parâmetros: os **reais** (que a física usa) e os do **controlador** (o modelo que ele acredita). A "carga extra" da interface muda só os reais, o que simula erro de modelo.

## 4. Controle em cascata

```
alvo (y, z) ─► PID posição ─► (a_y, a_z) ─► φ_ref, F ─► PID ângulo ─► M ─► mixer ─► f_esq, f_dir
                 100 Hz                                    250 Hz
```

**Laço externo (posição).** Cada eixo tem um PID que devolve uma aceleração desejada. O vetor de empuxo que produz essa aceleração é `m · (a_y, g + a_z)`, então:

```
φ_ref = atan2(−a_y, g + a_z)        (limitado à inclinação máxima)
F     = m · (g + a_z) / cos φ       (mais empuxo quando inclinado, para não cair)
```

**Laço interno (ângulo).** Um PID devolve a aceleração angular desejada; `M = I · α`.

**Ganhos normalizados.** Os PIDs devolvem acelerações (m/s² e rad/s²), não forças. Assim os ganhos não dependem da massa e cada laço, sozinho, é um sistema de 2ª ordem:

```
ë + kd·ė + kp·e = 0   →   kp = ωn²,   kd = 2·ζ·ωn
```

| Laço | kp  | kd  | ωn (rad/s) | ζ   |
| ---- | --- | --- | ---------- | --- |
| y    | 12  | 7   | 3,5        | 1,0 |
| z    | 16  | 8   | 4          | 1,0 |
| φ    | 625 | 40  | 25         | 0,8 |

O laço de ângulo é ~6× mais rápido que o de posição. Essa **separação de bandas** é o que deixa tratar o laço interno como "instantâneo" ao projetar o externo.

**Por que ki = 0 por padrão.** Como o peso já é compensado (o `g` dentro de F), um PD não tem erro em regime se o modelo estiver certo. O integrador só ajuda quando o modelo erra, e tem custo: o zero que ele adiciona causa sobressinal e uma "cauda" lenta até o erro zerar. Com carga extra de 20% e ki = 0, o drone para 0,12 m abaixo do alvo (`Δm·g / (m·kp)`); com ki > 0 ele chega lá, mas com sobressinal.

**Derivada da medida.** O termo D usa a velocidade medida (`−kd · v`), não a derivada do erro. Quando o alvo pula, a derivada do erro seria um pico enorme ("chute derivativo"); a velocidade não pula.

## 5. Saturação, mixer e anti-windup

**Mixer** (`src/control/mixer.ts`): inverte `F, M → f_esq, f_dir`. Quando não cabe em `[0, f_max]`, o **momento tem prioridade**: primeiro limita M ao possível, depois desloca o empuxo total até os dois rotores caberem. Manter o drone de pé vale mais que manter a altura.

**Anti-windup** (`src/control/pid.ts`): integração condicional. Se a saída do PID está saturada e o erro empurra ainda mais para o mesmo lado, o integrador não acumula. Sem isso, o integrador "carrega" enquanto o drone não consegue responder e depois devolve tudo de uma vez, num sobressinal grande.

## 6. Experimentos para fazer na página

O critério de "pronto" da Fase 1 pede explicar o efeito de cada ganho e ver o sistema ficar instável de propósito. Os presets da interface preparam isso:

1. **Pouco amortecimento (kd baixo):** o drone oscila em torno do alvo. kd é o "freio".
2. **Ângulo lento (cascata sem separação):** o laço de ângulo fica quase tão lento quanto o de posição. O drone balança e pode divergir: a cascata deixa de funcionar.
3. **Instável (ganho de ângulo alto demais):** com kp do ângulo muito alto, o laço discreto a 250 Hz e a saturação dos motores fazem o ângulo oscilar e o drone capota.
4. **Com integrador + carga extra:** coloque 30% de carga com o preset padrão (fica abaixo do alvo) e depois troque para "Com integrador" (corrige, com sobressinal).
5. **Integrador agressivo (windup):** leve o alvo para longe, desligue o anti-windup e compare o sobressinal.
6. **Integradores:** troque RK4 por Euler semi-implícito. A 500 Hz quase não muda nada, o que mostra que o passo é pequeno o bastante.

Perguntas para responder sozinho: por que aumentar kp do ângulo deixa o drone mais "firme" até certo ponto e depois instável? O que acontece com o empuxo dos rotores (gráfico de baixo) numa manobra lateral rápida?
