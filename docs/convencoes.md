# Convenções

> Definidas na Fase 0 e **não mudam** depois. Erros de eixo e de quatérnio são a causa nº 1 de bugs em simuladores de drone; na dúvida, volte aqui.

## Unidades

- SI em todo o núcleo: metro, segundo, quilograma, radiano, newton, N·m.
- Graus, km/h, % de acelerador etc. **só na interface**, convertidos na borda.
- Velocidade dos motores em rad/s (não RPM) dentro do núcleo.

## Referenciais

### Mundo: ENU (sufixo `_W`)

| Eixo | Aponta para |
| ---- | ----------- |
| x    | leste       |
| y    | norte       |
| z    | **cima**    |

Gravidade: `g_W = (0, 0, -9.81) m/s²`. O chão é o plano z = 0.

### Corpo: FLU (sufixo `_B`)

| Eixo | Aponta para |
| ---- | ----------- |
| x    | frente      |
| y    | esquerda    |
| z    | cima        |

Origem no centro de massa. Com o drone nivelado e de nariz para o leste, os eixos do corpo coincidem com os do mundo.

Ângulos (só para exibição e entrada manual): rolagem φ em torno de x, arfagem θ em torno de y, guinada ψ em torno de z, todos pela regra da mão direita. Ou seja, com FLU, **arfagem positiva abaixa o nariz** e **guinada positiva vira para a esquerda (anti-horário visto de cima)**.

### Three.js (só em `src/render/`)

O Three.js usa y para cima. A conversão é uma rotação de -90° em torno de x:

```
Three.x =  ENU.x   (leste)
Three.y =  ENU.z   (cima)
Three.z = -ENU.y   (norte vira -z)
```

Implementada **apenas** em `src/render/enuParaThree.ts` e testada em `tests/render/enuParaThree.test.ts`. Na cena, um grupo-raiz `mundoENU` recebe essa rotação; tudo dentro dele é descrito direto em ENU.

## Quatérnios

- Convenção de **Hamilton** (`i² = j² = k² = ijk = -1`), ordem **`(w, x, y, z)`**, com `w` escalar.
- `q_WB` representa a rotação **corpo → mundo**: `v_W = q_WB ⊗ v_B ⊗ q_WB*`.
- Quatérnio unitário, **normalizado após cada passo de integração**.
- Atenção: o Three.js guarda `(x, y, z, w)`. A troca de ordem também só acontece no render.
- Referência: J. Solà, _Quaternion kinematics for the error-state Kalman filter_ (2017), que usa a mesma convenção.

## Nomes

- Sufixo de referencial quando houver ambiguidade: `pos_W`, `vel_W`, `omega_B`, `F_B`, `tau_B`.
- Rotações com origem e destino: `q_WB` (corpo → mundo), `R_WB`.
- Unidade no nome quando não for SI: `angulo_graus`, `rpm`.

## Motores: configuração em X

**Suposição (aguardando confirmação do Vitor):** numeração e sentido de giro iguais ao "Quadrotor X" do PX4, porque o escopo já usa o PX4 como referência de arquitetura.

Vista **de cima**, nariz para cima na figura (+x do corpo):

```
                 frente (+x_B)
                      ▲
        M3 (CW) ↻     │     ↺ M1 (CCW)
              ╲       │       ╱
               ╲      │      ╱
                ╲   ┌───┐   ╱
   +y_B ◄─────────  │ ● │  ─────────
   (esquerda)   ╱   └───┘   ╲
               ╱             ╲
              ╱               ╲
        M2 (CCW) ↺          ↻ M4 (CW)
```

| Motor | Posição         | `posicao_B` (L = braço) | Giro visto de cima |
| ----- | --------------- | ----------------------- | ------------------ |
| M1    | frente-direita  | `( +L/√2, -L/√2, 0 )`   | anti-horário (CCW) |
| M2    | trás-esquerda   | `( -L/√2, +L/√2, 0 )`   | anti-horário (CCW) |
| M3    | frente-esquerda | `( +L/√2, +L/√2, 0 )`   | horário (CW)       |
| M4    | trás-direita    | `( -L/√2, -L/√2, 0 )`   | horário (CW)       |

- Motores na mesma diagonal giram no mesmo sentido (M1/M2 CCW, M3/M4 CW).
- Em código, arrays de motores têm índice 0–3 correspondendo a M1–M4.
- Giro CCW visto de cima é rotação **positiva** em torno de +z_B. O torque de reação da hélice sobre o corpo é **oposto** ao giro dela.
- As hélices do hello world (laranja = CW, azul = CCW) seguem esta tabela; use a página para conferir visualmente.

## Tempo

- Passo de física fixo (500 Hz–1 kHz), desacoplado da renderização.
- Ao voltar de uma aba em segundo plano, limitar o tempo acumulado em vez de "recuperar" minutos de física.
- Aleatoriedade sempre por RNG com seed. O ESLint bloqueia `Math.random`, `window`, `document` e `three` dentro das pastas do núcleo.
