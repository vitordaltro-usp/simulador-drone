# Fase 6: LIDAR e ambiente desconhecido

Notas da Fase 6. Código em `src/world/raycast.ts` (percurso de raio pela grade), `src/perception/lidar.ts` (o sensor), `src/perception/mapaOcupacao.ts` (mapa com log-odds), `src/sim/episodioExploracao.ts` (a cola) e pequenas mudanças em `src/sim/navegadorDinamico.ts`; a página é `fase6.html`.

Roteiro de revisão sugerido, do mais importante ao menos:

1. `src/perception/mapaOcupacao.ts`: o modelo inverso do sensor e o log-odds (o "coração" da fase, ~150 linhas)
2. `src/world/raycast.ts`: o algoritmo de Amanatides & Woo (usado pelo LIDAR e pelo mapa)
3. `src/sim/navegadorDinamico.ts`: `mapaMudou`, `trajetoriaLivre`, `frenteVista`, o ponto de parada sobre a trajetória e `zerarIntegradoresHorizontais`
4. `src/perception/lidar.ts`: direções dos feixes, giro pela atitude, ruído
5. `src/sim/episodioExploracao.ts`: relógios (500 / 20 / 10 Hz) e métricas
6. Testes: `tests/world/raycast.test.ts`, `tests/perception/lidar.test.ts`, `tests/perception/mapaOcupacao.test.ts`, `tests/sim/fase6.test.ts`

## 1. O que muda em relação à Fase 5

Até a Fase 5, o drone recebia uma cópia das paredes: o mapa de crença começava igual ao mundo. Agora ele começa **vazio** e só o LIDAR enche:

```
mundo (voxels) ──► LIDAR ──► mapa de ocupação ──► mapa binário ──► navegador (Fase 5)
     │             10 Hz      log-odds             (mesma grade)      20 Hz
     └──────────────────► colisão (física, 500 Hz) ◄───────────────────┘
```

O navegador é o mesmo da Fase 5. O "mapa estático" dele passou a ser a grade binária que o mapa de ocupação atualiza no lugar, a cada varredura.

## 2. O LIDAR (ADR-023)

Cada feixe é uma direção fixa no corpo do drone (azimute × elevação). A cada varredura, giramos as direções pela atitude atual e lançamos os raios no mundo. Um raio anda pela grade **de face em face** (Amanatides & Woo, 1987): para cada eixo guardamos o `t` da próxima face (`tMax`) e quanto `t` custa atravessar uma célula (`tDelta`), e sempre avançamos no eixo do menor `tMax`. Assim nenhuma quina é pulada e cada célula é visitada uma vez. O raio para no primeiro voxel ocupado, no chão (z = 0) ou no alcance.

| Sensor (preset)         | Feixes        | Elevação  | Alcance | Ruído σ |
| ----------------------- | ------------- | --------- | ------- | ------- |
| 3D, 16 canais (padrão)  | 120 × 16      | −25°…+25° | 6 m     | 2 cm    |
| 2D, 1 canal             | 120           | 0°        | 6 m     | 2 cm    |
| Multi-ranger (5 feixes) | 5 (±x, ±y, z) | —         | 4 m     | 1 cm    |

O multi-ranger imita o "Multi-ranger deck" do Crazyflie real. Um LIDAR 3D de verdade não caberia num drone de 30 g; aqui ele é um sensor de estudo.

## 3. O mapa de ocupação (ADR-024)

Cada voxel guarda `L = ln(p / (1 − p))`. Começa em 0 (p = 0,5). Cada feixe:

- passa pela célula → `L += ln(0,4/0,6) ≈ −0,41`;
- termina na célula → `L += ln(0,7/0,3) ≈ +0,85`;
- sem retorno (nada no alcance) → só limpa, até o alcance.

`L` fica preso em [−2; 3,5] para o mapa conseguir mudar de ideia. Parede no mapa binário: `L > 0,5` (um acerto basta). "Sei que está livre": `L < −0,3`.

Quatro detalhes que fizeram diferença (todos medidos):

1. **A superfície cai na face do voxel.** Com ruído, metade das medidas cairia na célula livre da frente e engrossaria as paredes. A célula acertada é a do ponto medido + `4σ + 1 cm` adiante (7 cm com σ = 2 cm). Com 1/4 de voxel fixo (12,5 cm), os feixes de raspão "atravessavam" quinas e marcavam a célula de trás: ~3× mais paredes falsas.
2. **Uma atualização por célula por varredura**, e ocupado ganha de livre. Sem isso, as células perto do drone, cruzadas por dezenas de feixes, ficavam com certeza máxima numa varredura só.
3. **Remoção do chão:** ponto a menos de 10 cm do chão é chão, não vira parede. Sem isso o ruído criava paredes falsas na camada de baixo (`k = 0`).
4. **A célula do drone é livre.** Encostado numa parede, 1 920 feixes geram uns poucos acertos falsos por varredura na célula do próprio drone (ruído de 3,5σ). Uma vez o drone "se viu dentro de uma parede" e o A\* recusou a largada.

## 4. Navegar sem conhecer o mapa (ADR-025)

- **Desconhecido = livre** (planejamento otimista): o A\* passa pelo que ainda não foi visto.
- **Parede nova no caminho → replaneja.** A cada varredura que cria paredes, o navegador confere o resto da trajetória (trechos de 0,1 s, com a margem) e, se ela bate, replaneja do estado atual, como na Fase 5. Se não achar caminho, freia.
- **Só entra no que já viu livre.** O trecho da trajetória dentro da distância de frenagem (v²/2a) + 0,3 m precisa cair em células vistas livres; senão o drone freia e espera. Isso não muda nada com o LIDAR 3D, mas troca batidas por esperas com sensores fracos (seção 5).
- **Velocidade máxima de 2 m/s** (e não 3 m/s como na Fase 4): a 3 m/s houve 1 batida em 50 voos.
- **A freada para sobre a trajetória** (já conferida contra o mapa), e não em linha reta pela velocidade, que numa curva caía perto de uma parede.

### Achado: o integrador de velocidade numa freada (ADR-026)

No benchmark, o drone às vezes raspava numa coluna logo depois de "retomar o voo". O erro de seguimento ficava em ~20 cm por segundos. A causa: na freada, o erro de velocidade é enorme por meio segundo, e o integrador da velocidade (ki = 1, ADR-013) acumulava ~1 m/s². Ao retomar, esse resto empurrava o drone para o lado. Agora o navegador zera os integradores de x e y ao frear e ao retomar (o de z fica: ele guarda o ajuste do empuxo para pairar). Com isso o LIDAR 3D passou de 199 para 200 chegadas em 200 voos. Isso também vale para a Fase 5.

## 5. Benchmark

Cinco cenários prontos, 20 seeds de ruído cada, padrão (LIDAR 3D, 2 m/s, margem 0,15 m):

| Cenário             | Chegou | Tempo médio | Células conhecidas certas |
| ------------------- | ------ | ----------- | ------------------------- |
| Labirinto           | 20/20  | 13,6 s      | 96,9%                     |
| Parede com passagem | 20/20  | 13,6 s      | 99,6%                     |
| Janela no alto      | 20/20  | 8,7 s       | 99,6%                     |
| Floresta de colunas | 20/20  | 14,2 s      | 95,0%                     |
| Vazio               | 20/20  | 5,9 s       | 100%                      |

Com o mapa conhecido e os mesmos 2 m/s, o labirinto leva 9,6 s e a floresta 9,3 s: descobrir o mapa custa de 40% a 50% a mais de tempo nos cenários com paredes. Das paredes que ficaram à vista, 92–100% foram marcadas; os erros restantes são quase todos paredes falsas encostadas em paredes de verdade (quinas), e "falsos livres" (o erro perigoso) ficam entre 0 e 2 células por voo.

Comparando sensores (100 voos cada, 2 m/s):

| Sensor       | Só entra no que viu | Otimista puro       |
| ------------ | ------------------- | ------------------- |
| 3D, 16 can.  | 100 chegou          | 100 chegou          |
| 2D, 1 canal  | 66 chegou, 4 bateu  | 79 chegou, 21 bateu |
| Multi-ranger | 23 chegou, 51 bateu | 34 chegou, 66 bateu |

O 2D não vê acima nem abaixo do plano dele: na "Parede com passagem" o A\* otimista manda o drone por cima da parede, para um espaço que ele nunca enxerga. A regra "só entra no que viu" troca essas batidas por esperas. O multi-ranger vê tão pouco que nem devagar (0,5–1 m/s) passa da metade dos voos; ele ainda bate quando a freada passa raspando numa quina que nenhum dos 5 feixes viu.

CPU: LIDAR + mapa levam ~1,2 ms por varredura (1 920 feixes) no navegador.

## 6. Limitações e próximos passos

- A velocidade faz "serrote" (acelera, freia, acelera): cada parede nova gera um replanejamento que começa do estado atual, e algumas viram freadas. Um planejador que considere o desconhecido com custo (em vez de livre) suavizaria isso.
- Pose perfeita (D10): sem deriva de odometria, o mapa nunca "borra". SLAM ficaria para depois.
- Os obstáculos móveis da Fase 5 não estão no LIDAR. Juntar os dois pede associação de dados de verdade (agrupar pontos em objetos), que o ADR-022 já apontava.
- Varredura instantânea (sem distorção de movimento).

## 7. Experimentos sugeridos

1. Abaixe o ruído para 0 e depois suba para 0,08 m: veja as paredes falsas aparecerem (botão "mundo verdadeiro" e as cores amarelas de pouca certeza).
2. Desligue "só entrar onde já viu livre" e voe com o preset 2D na "Parede com passagem".
3. Suba a velocidade máxima para 3–4 m/s no labirinto e rode o benchmark.
4. Reduza o alcance para 2 m: o drone entra em becos sem saída antes de ver o fim deles.
