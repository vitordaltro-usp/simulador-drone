# Fase extra (6b): chegar só com a direção do destino

Notas da fase extra entre a Fase 6 e a Fase 7. O LIDAR e o mapa de ocupação são os da Fase 6, mas o drone **não sabe onde fica o destino**: tem só uma bússola que aponta para ele. Código em `src/perception/bussola.ts` (bússola e marcador), `src/planning/metaDirecao.ts` (meta virtual e fronteiras), `src/planning/bug.ts` (o Bug, para comparar), `src/sim/episodioDirecao.ts` (a cola) e uma mudança pequena em `src/sim/navegadorDinamico.ts` (`trocarChegada`); a página é `fase6b.html`.

Roteiro de revisão sugerido, do mais importante ao menos:

1. `src/planning/metaDirecao.ts`: campo de custos (Dijkstra), meta na direção e fronteira (~200 linhas)
2. `src/sim/episodioDirecao.ts`: `escolherMeta` (raio horizontal, utilidade, compromisso) e `passoMapa`
3. `src/sim/navegadorDinamico.ts`: `trocarChegada`, `trocarChegadaParado` e o teste `chegada !== chegadaPlanejada`
4. `src/planning/bug.ts`: o Bug de bússola
5. `src/perception/bussola.ts`
6. Testes: `tests/planning/metaDirecao.test.ts`, `tests/planning/bug.test.ts`, `tests/perception/bussola.test.ts`, `tests/sim/fase6b.test.ts`

## 1. O problema

O A\* precisa de um destino. Aqui o drone só tem:

- **Bússola (D15, ADR-027):** a cada varredura (10 Hz), a direção unitária 3D do drone até o destino (azimute e elevação), nunca a distância. Pense num rádio-farol. Ruído opcional em graus.
- **Marcador (D16, ADR-027):** o destino tem um marcador que o drone reconhece a até 6 m, se nenhuma parede estiver no meio (um raio no mundo verdadeiro, como um feixe do LIDAR). Visto o marcador, o drone passa a saber a posição do destino e termina com o navegador da Fase 6.

A arena (os limites da grade) é conhecida, como na Fase 6.

## 2. Meta virtual (D17, ADR-028)

A cada 0,5 s (e sempre que o drone chega numa meta ou não acha caminho), escolhemos uma **meta virtual** e entregamos ao navegador da Fase 6 como se fosse a chegada:

```
mapa de crença ──► C-space ──► Dijkstra a partir do drone (custo até TODAS as células)
                                    │
     raio da bússola (horizontal) ──┼──► célula alcançável MAIS DISTANTE no raio ──► útil? ──► meta
                                    │                                                  │ não
                                    └──► melhor fronteira (custo + 2 m/rad × ângulo) ◄──┘
```

**Por que a mais distante no raio.** Todo raio da bússola passa pelo destino. Ir "o mais longe possível na direção" passa por ele, ou perto dele, e o marcador aparece no caminho. Como o desconhecido conta como livre (D14), o caminho até lá costuma atravessar o que o drone ainda não viu: isso já é explorar. Quando uma parede aparece no caminho, o navegador replaneja como na Fase 6.

**Raio horizontal.** O raio usa só o azimute, num nível de altura: o do drone, um acima ou um abaixo se a elevação passar de 5° (meio voxel a 6 m). Com o raio 3D, o trecho depois do destino descia até o chão ou subia até o teto, e o drone ficava subindo e descendo atrás de metas tortas.

**Quando a meta na direção não serve.** Se ela está a menos de 1 m, ou se já foi **vista livre**, tudo o que vem depois dela na direção é parede conhecida: ir até lá não ensina nada (é um beco). Aí entra a **fronteira**: célula vista livre, alcançável, com uma vizinha de lado desconhecida, no nível da meta ou num vizinho. Nota = custo do caminho (m) + 2 × ângulo até a direção (rad): perto e alinhada ganha. Vizinhas desconhecidas acima e abaixo não contam: o LIDAR (±25°) sempre deixa buracos no teto e no chão perto das paredes, e contá-los fazia o drone subir e descer à toa.

**Compromisso.** Perto do destino a direção gira rápido, e a meta nova caía ora de um lado, ora do outro de um obstáculo. Na "Sala com porta nos fundos" o drone ia e voltava: 49 s de média. Agora a meta atual fica enquanto ainda serve (alcançável, ainda não vista livre ou, se fronteira, ainda com vizinha desconhecida) e a nova não custar menos de 70% do caminho até a atual. Com isso a sala caiu para 17 s.

**Por que não D\* Lite.** O D\* Lite reaproveita a busca anterior quando o mapa muda. Aqui o mapa tem 2 400 células e o Dijkstra + A\* levam ~1 ms; o ganho não pagaria o código a mais. Fica como extensão.

## 3. O Bug de bússola (ADR-029)

Para comparar: um piloto **sem mapa** (Lumelsky & Stepanov, 1987), em altura fixa, que decide só com a varredura atual:

- **Rumo:** voa na direção da bússola enquanto o corredor à frente (±0,3 m) estiver livre por mais de 0,8 m.
- **Contorno:** segue a parede com ela à direita, a 0,6 m, pelo ponto de parede mais perto: com n = (drone − q)/|drone − q|, a tangente é t = (n.y, −n.x) e a velocidade é v = vMax · normalizar(t + 3 · (0,6 − d) · n).
- **Sai do contorno** depois de andar 0,5 m, se a direção do destino estiver livre e apontar para longe da parede.

Não é o Bug2 clássico: ele precisa da "linha M" (largada → destino), que exige saber onde o destino está.

## 4. Benchmark

10 seeds por cenário, LIDAR 3D padrão, 2 m/s no mapa e 1 m/s no Bug. "Conhecido" = Fase 6 (o drone sabe a posição do destino, mas não o mapa).

| Cenário                   | Conhecido (Fase 6) | Mapa + meta virtual | Mapa, bússola σ = 5° | Bug de bússola         |
| ------------------------- | ------------------ | ------------------- | -------------------- | ---------------------- |
| Beco em U                 | 10/10, 11,9 s      | 10/10, 11,9 s       | 10/10, 12,3 s        | 0/10 (anda em círculo) |
| Sala com porta nos fundos | 10/10, 16,4 s      | 10/10, 16,9 s       | 10/10, 17,1 s        | 10/10, 15,5 s          |
| Labirinto                 | 10/10, 13,5 s      | 10/10, 14,7 s       | 10/10, 14,5 s        | 0/10 (anda em círculo) |
| Parede com passagem       | 10/10, 13,3 s      | 10/10, 14,9 s       | 10/10, 15,9 s        | 10/10, 11,3 s          |
| Janela no alto            | 10/10, 8,7 s       | 10/10, 9,3 s        | 10/10, 9,4 s         | 10/10, 14,6 s          |
| Floresta de colunas       | 10/10, 14,7 s      | 10/10, 15,1 s       | 10/10, 13,8 s        | 10/10, 23,1 s          |
| Vazio                     | 10/10, 5,9 s       | 10/10, 6,1 s        | 10/10, 6,1 s         | 10/10, 7,4 s           |

O que a tabela mostra:

- **Saber só a direção custa pouco** quando há mapa: de 0% a 12% a mais de tempo que a Fase 6, que sabia a posição. O otimismo (desconhecido = livre) já faz o trabalho de explorar; a meta virtual só diz "para lá".
- **O Bug falha onde a geometria engana**: no beco em U e no labirinto ele contorna, vê a direção livre, sai, e volta para o mesmo lugar (sem memória). Onde basta contornar, ele é até mais rápido (anda colado na parede, sem frear para replanejar).
- **As fronteiras quase não entram** nesses cenários (0–9 por voo, quase todas na sala): com o desconhecido livre, a meta na direção quase sempre é alcançável "por fora".

## 5. Limitações e próximos passos

- A bússola dá a direção a cada instante. Com duas leituras de lugares diferentes dá para **triangular** a posição do destino; não fazemos isso de propósito, para o problema não virar a Fase 6.
- A meta usa o raio horizontal; um destino muito acima ou abaixo só é alcançado depois que o marcador aparece.
- D\* Lite e um custo extra no desconhecido (para suavizar o "serrote" de velocidade) seguem como extensões.
- O Bug voa em 2D e não usa a janela do cenário "Janela no alto" (dá a volta).

## 6. Experimentos sugeridos

1. "Os dois ao mesmo tempo" no "Beco em U": veja o Bug entrar no U e não sair.
2. Ruído da bússola em 15–20°: até onde a meta virtual aguenta?
3. Alcance do marcador em 2 m: o drone precisa chegar bem mais perto para "ver" o destino.
