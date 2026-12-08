# Fase 3: mapa de voxels e A\*

Notas da Fase 3. Código em `src/world/` (mundo e colisão), `src/planning/` (inflação, A\*, linha de visada) e `src/sim/navegacao.ts` (liga o plano ao controlador da Fase 2); a página é `fase3.html`.

Roteiro de revisão sugerido, do mais importante ao menos:

1. `src/planning/aEstrela.ts`: o A\* (≈ 230 linhas, metade comentário)
2. `src/planning/heapMin.ts`: a lista aberta
3. `src/planning/inflacao.ts` e `src/planning/linhaDeVisada.ts`
4. `src/planning/planejador.ts` e `src/sim/navegacao.ts`: a cola
5. `tests/planning/*.test.ts`: o que está sendo garantido

## 1. O mundo em voxels

O espaço é dividido em cubos de lado `res` (padrão 0,5 m; dá para trocar para 0,25 m na página). Cada célula `(i, j, k)` é livre ou ocupada e guarda 1 byte num `Uint8Array`:

```
indice = i + nx·(j + ny·k)          célula (i, j, k) = caixa [origem + (i,j,k)·res, origem + (i+1,j+1,k+1)·res]
```

i cresce para leste, j para norte, k para cima (ENU). A origem fica no chão e o mapa é centrado em x = y = 0. Os cenários prontos têm 20 × 20 × 6 células (10 m × 10 m × 3 m).

Há **dois** mapas, como manda a seção 3 do escopo:

| Mapa              | Quem lê                                      | Na Fase 3          |
| ----------------- | -------------------------------------------- | ------------------ |
| mundo (verdade)   | física: colisão drone × voxels (`sim.mundo`) | o que você desenha |
| crença (do drone) | só o planejador                              | uma cópia do mundo |

Na Fase 5 a crença passa a vir do sensor e os dois deixam de ser iguais; o código já respeita a separação (`iniciarVoo` clona o mundo e entrega só o clone ao planejador).

## 2. Espaço de configuração (inflação)

O drone não é um ponto. Em vez de testar "o drone de 14 cm cabe aqui?" em cada passo, engordamos os obstáculos e planejamos para um **ponto**: se o ponto fica fora dos obstáculos engordados, o drone real fica a pelo menos a margem de qualquer obstáculo.

Regra usada (`inflar`): cada voxel ocupado vira uma caixa aumentada de `margem` para todos os lados. Uma célula fica bloqueada se o seu **centro** cai dentro de alguma dessas caixas. O chão também conta: células com centro abaixo de `margem` ficam bloqueadas.

A margem padrão é **0,15 m** = raio do Crazyflie (7 cm, braço + hélice) + 8 cm de folga para o erro de seguimento do controlador.

| voxel  | margem | o que a inflação bloqueia                                                                 |
| ------ | ------ | ----------------------------------------------------------------------------------------- |
| 0,5 m  | 0,15 m | nada além dos blocos (o centro da vizinha está a 0,25 m); quem protege é a regra de quina |
| 0,25 m | 0,15 m | a "casca" de 26 vizinhas (centros a 0,125 m em cada eixo)                                 |

### Por que o caminho todo fica livre, e não só os centros

O A\* só olha centros de célula. O drone voa os **segmentos** entre eles. Dois cuidados garantem que o segmento também está fora dos obstáculos engordados:

1. **Não cortar quina.** Um passo diagonal só vale se todas as células "no caminho" estão livres. Ex.: para andar `(+1, +1, 0)`, as células `(+1, 0, 0)` e `(0, +1, 0)` também precisam estar livres. Para um passo de canto `(+1, +1, +1)`, as 7 células do cubinho 2×2×2.
2. **Caixa engordada tem lado ≥ res.** Num eixo, um intervalo de comprimento ≥ res que encosta em `[a, a + res]` contém `a` ou `a + res`. Fazendo isso nos três eixos: se a caixa engordada encosta no cubo formado pelos centros vizinhos, ela contém um dos **cantos** desse cubo, que é um centro de célula. Mas todos esses centros foram conferidos como livres. Logo, nenhuma caixa encosta no cubo, e o segmento (que está dentro do cubo) é livre.

Resultado: todo ponto do caminho do A\* fica a pelo menos `margem` dos voxels. O teste `todos os cenários prontos têm caminho com folga ≥ margem` confere isso por amostragem.

## 3. O A\* passo a passo

Custos em "células": passo de face = 1, de aresta = √2, de canto = √3. O planejador converte para metros no fim.

```
g[largada] = 0;  aberta = { largada com f = h(largada) }
enquanto aberta não está vazia:
    n = retira de aberta o de menor f            (empate: maior g)
    se n já foi fechada: pula                    (cópia antiga no heap)
    fecha n
    se n == chegada: reconstrói pelos "pai" e devolve
    para cada um dos 26 vizinhos v de n:
        se v bloqueada, fora da grade ou o passo corta quina: pula
        gNovo = g[n] + custo(n → v)
        se gNovo < g[v]:
            g[v] = gNovo;  pai[v] = n
            insere v em aberta com f = gNovo + h(v)
aberta vazia → não existe caminho
```

Detalhes de implementação que valem a pena revisar:

- **Heap com cópias** ("lazy deletion"): quando o g de uma célula melhora, inserimos de novo em vez de procurar e atualizar no heap. A cópia velha sai depois e é ignorada (`fechada[n] === 1 || atual.g > g[n]`). Mais simples e, na prática, tão rápido quanto.
- **Fechar é definitivo** porque as heurísticas são **consistentes** (`h(n) ≤ custo(n→v) + h(v)`, conferido no teste). Com heurística consistente, quando uma célula sai do heap o g dela já é o menor possível.
- **Desempate por maior g**: entre células de mesmo f, prefere a que já andou mais (mais perto da chegada). Não muda o custo do caminho, mas evita expandir uma "faixa" inteira de empatados em mapas abertos.
- **Arrays tipados** (`Float64Array` para g, `Int32Array` para pai, `Uint8Array` para fechada), indexados pelo índice linear da célula: sem `Map`, sem objetos por célula.

### Heurísticas

Com as diferenças em módulo ordenadas `a ≥ b ≥ c`:

| nome       | h                           | comentário                                                          |
| ---------- | --------------------------- | ------------------------------------------------------------------- |
| zero       | 0                           | vira Dijkstra: explora em "bolha"                                   |
| euclidiana | √(a² + b² + c²)             | admissível, mas subestima (na grade não se anda em qualquer ângulo) |
| octil      | √3·c + √2·(b − c) + (a − b) | custo exato da grade sem obstáculos: a melhor admissível possível   |

Admissível = nunca passa do custo real → o A\* devolve o caminho mais curto **na grade**. O teste `é ótimo` compara o custo com o Dijkstra em 30 mapas aleatórios.

## 4. Simplificação por linha de visada

O caminho da grade sai em zigue-zague de 45°. A simplificação gulosa (`simplificarCaminho`) mantém uma âncora e avança enquanto o segmento âncora → próximo ponto estiver livre; quando deixa de estar, o último ponto visível vira waypoint.

"Livre" (`segmentoLivre`) usa a **mesma regra** da inflação, mas exata para o segmento todo: o segmento não pode tocar nenhuma caixa engordada (teste das placas / _slab test_ em `src/world/geometria.ts`). Assim a simplificação nunca piora a folga.

No labirinto: 24 células → 9 waypoints, 13,6 m → 12,7 m.

O resultado não é o menor caminho possível em linha reta (isso seria o Theta\*, D6), mas fica perto.

## 5. Seguir o caminho e detectar colisão

- `iniciarVoo` planeja, põe o drone no chão embaixo da largada (ou pairando nela, se a subida estiver bloqueada) e entrega os waypoints à `Missao` da Fase 2, sem repetir. O nariz aponta para o próximo ponto.
- Critério de chegada em cada ponto: a menos de 10 cm e abaixo de 0,3 m/s, por 0,1 s. Parar em cada canto deixa o voo "picotado", mas o controlador segue praticamente uma reta entre os pontos, que é o que o planejador garantiu. A trajetória suave é a Fase 4.
- **Colisão** (`voxelEmColisao`): esfera de 7 cm × caixas dos voxels do **mundo**, a cada passo de física (500 Hz), olhando só as células em volta. Ao bater, o drone desarma e congela onde bateu, e a página mostra "BATEU".

Resultado nos 5 cenários prontos (teste `navegação autônoma`): todos chegam sem bater. Folga mínima medida durante o voo: 0,18 m no labirinto (a margem pedida é 0,15 m; o drone usa 0,07 m dela).

## 6. Experimentos sugeridos

1. **Heurísticas.** No labirinto, clique em "Só planejar" (P) com cada heurística e anote o número de células expandidas (referência: zero 1132, euclidiana 342, octil 179). Ligue "mostrar células expandidas": com h = 0 a bolha se espalha para todo lado; com a octil, ela se estica na direção da chegada. O comprimento do caminho deve ser o mesmo nas três.
2. **Margem.** Em "Parede com passagem" (passagem de 1 m, voxel de 0,5 m), preveja no papel a partir de que margem o planejador diz que não há caminho. Depois suba a margem na página até isso acontecer. (Resposta: 0,25 m, porque os centros das células da passagem estão a 0,25 m das paredes e "encostar" conta como bloqueado. Repare que um drone de verdade com 0,25 m de margem de cada lado ainda caberia numa passagem de 1 m se voasse exatamente no meio: a grade só deixa voar por centros de célula.)
3. **Margem zero.** Ponha margem 0 e voe no labirinto, na janela e na floresta. Nos três o drone bate (nos testes, no 1º canto do labirinto aos 2,6 s): o caminho passa raspando nas quinas e o drone tem 7 cm de raio. Na parede com passagem ele não bate. Por quê?
4. **Resolução.** Troque para voxel de 0,25 m. Quantas vezes mais células o A\* expande? Quanto tempo leva (aparece no status)? Referência dos testes, com a octil: parede 893 → 6194 células; floresta 176 → 715.
5. **Janela no alto.** Veja o caminho subir para passar pela janela: é o "3D" do A\* 3D. O que acontece se você desenhar um teto acima da janela?
6. **Desafio de código:** troque o desempate (menor g em vez de maior g) e veja quantas células a mais são expandidas no cenário "Vazio".

## Referências

- Hart, Nilsson & Raphael (1968), _A Formal Basis for the Heuristic Determination of Minimum Cost Paths_. O artigo original.
- Red Blob Games, _Introduction to the A\* Algorithm_ e _Implementation of A\*_ (redblobgames.com). A melhor explicação visual.
- LaValle, _Planning Algorithms_, cap. 4 (espaço de configuração).
