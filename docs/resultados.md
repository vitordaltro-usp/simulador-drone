# Resultados do benchmark

> Gerado por `npm run benchmark -- 10` (`tools/benchmark.ts`) em 2026-12-10, 126 s numa máquina com 4 núcleos. Tudo é determinístico (mesma seed = mesmo voo), menos a coluna de tempo de CPU. A página [`benchmark.html`](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html) roda o mesmo código no navegador.

## Navegação

10 seeds por cenário (a seed muda os agentes na Fase 5 e o ruído do LIDAR/bússola nas Fases 6 e 6b; a Fase 4 não tem nada aleatório e roda uma vez). Tempo e caminho são médias dos voos que chegaram; folgas são o pior caso entre todos os voos (distância do centro do drone à parede ou à superfície do agente; o drone tem raio de 0,07 m). "ms/plano" é a CPU média de uma chamada do planejador (A* + trajetória).

| Suíte                                 | Cenário                   | Sucesso | Tempo (s) | Caminho (m) | Folga parede (m) | Folga agente (m) | Colisões | Replanej. | ms/plano |
| ------------------------------------- | ------------------------- | ------- | --------- | ----------- | ---------------- | ---------------- | -------- | --------- | -------- |
| Mapa conhecido, trajetória suave (F4) | Labirinto                 | 1/1     | 9,2       | 13,6        | 0,23             | –                | 0        | 0,0       | 24,5     |
| Mapa conhecido, trajetória suave (F4) | Parede com passagem       | 1/1     | 8,2       | 15,4        | 0,28             | –                | 0        | 0,0       | 17,6     |
| Mapa conhecido, trajetória suave (F4) | Janela no alto            | 1/1     | 6,1       | 10,1        | 0,25             | –                | 0        | 0,0       | 4,6      |
| Mapa conhecido, trajetória suave (F4) | Floresta de colunas       | 1/1     | 7,2       | 12,5        | 0,25             | –                | 0        | 0,0       | 4,3      |
| Mapa conhecido, trajetória suave (F4) | Vazio                     | 1/1     | 4,7       | 7,2         | ≥ 1,5            | –                | 0        | 0,0       | 1,7      |
| Obstáculos dinâmicos (médio) (F5)     | Labirinto                 | 10/10   | 14,8      | 17,9        | 0,16             | 0,17             | 0        | 7,6       | 10,3     |
| Obstáculos dinâmicos (médio) (F5)     | Parede com passagem       | 10/10   | 13,4      | 20,0        | 0,14             | 0,40             | 0        | 7,0       | 6,7      |
| Obstáculos dinâmicos (médio) (F5)     | Janela no alto            | 10/10   | 9,2       | 12,2        | 0,17             | 0,23             | 0        | 4,9       | 6,2      |
| Obstáculos dinâmicos (médio) (F5)     | Floresta de colunas       | 10/10   | 9,5       | 14,0        | 0,15             | 0,48             | 0        | 4,1       | 16,1     |
| Obstáculos dinâmicos (médio) (F5)     | Vazio                     | 10/10   | 6,2       | 8,6         | ≥ 1,5            | 0,31             | 0        | 3,1       | 3,5      |
| Mapa desconhecido, LIDAR (F6)         | Labirinto                 | 10/10   | 13,5      | 17,0        | 0,14             | –                | 0        | 13,2      | 6,6      |
| Mapa desconhecido, LIDAR (F6)         | Parede com passagem       | 10/10   | 13,3      | 17,8        | 0,13             | –                | 0        | 7,4       | 4,8      |
| Mapa desconhecido, LIDAR (F6)         | Janela no alto            | 10/10   | 8,7       | 11,0        | 0,15             | –                | 0        | 2,0       | 5,9      |
| Mapa desconhecido, LIDAR (F6)         | Floresta de colunas       | 10/10   | 14,7      | 16,1        | 0,11             | –                | 0        | 16,8      | 14,1     |
| Mapa desconhecido, LIDAR (F6)         | Vazio                     | 10/10   | 5,9       | 7,2         | ≥ 1,5            | –                | 0        | 0,0       | 2,4      |
| Só a direção, meta virtual (F6b)      | Beco em U                 | 10/10   | 11,9      | 15,1        | 0,19             | –                | 0        | 7,9       | 5,3      |
| Só a direção, meta virtual (F6b)      | Sala com porta nos fundos | 10/10   | 16,9      | 19,6        | 0,14             | –                | 0        | 14,6      | 9,6      |
| Só a direção, meta virtual (F6b)      | Labirinto                 | 10/10   | 14,7      | 17,6        | 0,11             | –                | 0        | 13,0      | 15,1     |
| Só a direção, meta virtual (F6b)      | Parede com passagem       | 10/10   | 14,9      | 19,0        | 0,13             | –                | 0        | 9,0       | 5,6      |
| Só a direção, meta virtual (F6b)      | Janela no alto            | 10/10   | 9,3       | 11,2        | 0,16             | –                | 0        | 3,4       | 5,0      |
| Só a direção, meta virtual (F6b)      | Floresta de colunas       | 10/10   | 15,1      | 16,5        | 0,11             | –                | 0        | 17,0      | 17,1     |
| Só a direção, meta virtual (F6b)      | Vazio                     | 10/10   | 6,1       | 7,2         | ≥ 1,5            | –                | 0        | 1,0       | 2,6      |
| Só a direção, Bug de bússola (F6b)    | Beco em U                 | 0/10    | –         | –           | 0,21             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Sala com porta nos fundos | 10/10   | 15,5      | 16,3        | 0,30             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Labirinto                 | 0/10    | –         | –           | 0,14             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Parede com passagem       | 10/10   | 11,3      | 11,4        | 0,40             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Janela no alto            | 10/10   | 14,6      | 15,2        | 0,47             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Floresta de colunas       | 10/10   | 23,1      | 23,4        | 0,33             | –                | 0        | 0,0       | –        |
| Só a direção, Bug de bússola (F6b)    | Vazio                     | 10/10   | 7,4       | 7,1         | ≥ 1,5            | –                | 0        | 0,0       | –        |

Voos que não chegaram:

- Só a direção, Bug de bússola (F6b), Beco em U: tempo-esgotado (seeds 1, 2, 3, 4, 5, 6, 7, 8, 9, 10)
- Só a direção, Bug de bússola (F6b), Labirinto: tempo-esgotado (seeds 1, 2, 3, 4, 5, 6, 7, 8, 9, 10)

## Resposta a degrau

Drone pairando a 1 m; o alvo pula 1 m. Controlador padrão da Fase 2, sem reajuste. Acomodação = até ficar a menos de 5 cm do alvo.

| Degrau              | Sobressinal (%) | Subida 10–90% (s) | Acomodação (s) | Erro em regime (mm) |
| ------------------- | --------------- | ----------------- | -------------- | ------------------- |
| x (1 m para o lado) | 1,3             | 1,15              | 1,74           | 6,4                 |
| z (1 m para cima)   | 1,0             | 1,04              | 1,46           | 1,0                 |

## Robustez

Voo da Fase 4 no labirinto com massa real diferente da que o controlador acredita (linhas) e vento constante para leste (colunas). Erro = RMS da distância à referência durante o seguimento.

| Massa real | vento 0 m/s                | vento 2 m/s                | vento 4 m/s                | vento 6 m/s              |
| ---------- | -------------------------- | -------------------------- | -------------------------- | ------------------------ |
| 60%        | chegou, 14,0 s, erro 17 cm | chegou, 14,0 s, erro 17 cm | chegou, 14,0 s, erro 20 cm | bateu na parede em 8,3 s |
| 80%        | chegou, 11,4 s, erro 7 cm  | chegou, 12,7 s, erro 8 cm  | chegou, 14,0 s, erro 11 cm | bateu na parede em 8,3 s |
| 100%       | chegou, 9,2 s, erro 2 cm   | chegou, 12,2 s, erro 5 cm  | chegou, 14,0 s, erro 8 cm  | bateu na parede em 8,2 s |
| 120%       | chegou, 10,9 s, erro 8 cm  | chegou, 12,6 s, erro 8 cm  | chegou, 14,0 s, erro 9 cm  | bateu na parede em 8,1 s |
| 140%       | bateu na parede em 13,9 s  | bateu na parede em 13,9 s  | bateu na parede em 13,7 s  | bateu na parede em 8,0 s |
