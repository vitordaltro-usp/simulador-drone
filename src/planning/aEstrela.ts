import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { HeapMin } from './heapMin';

/**
 * A* em 3D numa grade de voxels, com 26 vizinhos.
 *
 * Entrada: a grade JÁ INFLADA (C-space, ver inflacao.ts). Uma célula é
 * transitável se está dentro da grade e livre. O drone é tratado como ponto
 * que anda de centro em centro de célula.
 *
 * Para cada célula n o algoritmo mantém:
 *   g(n)  custo do melhor caminho conhecido da largada até n
 *   h(n)  estimativa do custo de n até a chegada (heurística)
 *   f(n) = g(n) + h(n)
 * e repete: tira da lista aberta a célula de menor f, "fecha" (expande) essa
 * célula e tenta melhorar o g de cada vizinho passando por ela.
 *
 * Os custos aqui são em "células" (passo reto = 1). O planejador converte
 * para metros multiplicando pela resolução.
 *
 * Referências: Hart, Nilsson & Raphael (1968); Red Blob Games, "Introduction
 * to A*". Explicação passo a passo em docs/fase3-planejamento.md.
 */

export type NomeHeuristica = 'octil' | 'euclidiana' | 'zero';

export interface OpcoesAEstrela {
  /** padrão 'octil' (a distância exata na grade sem obstáculos) */
  heuristica?: NomeHeuristica;
  /** desiste depois de expandir tantas células (proteção para mapas enormes) */
  maxExpansoes?: number;
  /** guarda a ordem em que as células foram expandidas (para desenhar) */
  registrarExpandidas?: boolean;
}

export type MotivoAEstrela =
  'ok' | 'largada-bloqueada' | 'chegada-bloqueada' | 'sem-caminho' | 'limite';

export interface ResultadoAEstrela {
  motivo: MotivoAEstrela;
  /** células da largada até a chegada (inclusive), ou [] se não achou */
  caminho: Indice3[];
  /** custo do caminho, em células (∞ se não achou) */
  custo: number;
  /** quantas células foram expandidas (tiradas da lista aberta) */
  expandidas: number;
  /** índices lineares das células expandidas, em ordem (se pedido) */
  ordemExpansao: number[];
}

// ------------------------------------------------------------------ vizinhos

interface Movimento {
  di: number;
  dj: number;
  dk: number;
  /** comprimento do passo: 1 (face), √2 (aresta) ou √3 (canto) */
  custo: number;
  /**
   * Deslocamentos que precisam estar livres para o passo valer: todas as
   * combinações que "ligam ou desligam" cada componente não nula do passo.
   * Ex.: para (1, 1, 0) → (1, 0, 0), (0, 1, 0) e (1, 1, 0). Isso proíbe
   * "cortar quina": passar na diagonal espremido entre dois blocos.
   */
  conferir: readonly (readonly [number, number, number])[];
}

function criarMovimentos(): Movimento[] {
  const lista: Movimento[] = [];
  for (let dk = -1; dk <= 1; dk++) {
    for (let dj = -1; dj <= 1; dj++) {
      for (let di = -1; di <= 1; di++) {
        if (di === 0 && dj === 0 && dk === 0) continue;
        const conferir: [number, number, number][] = [];
        for (const a of di === 0 ? [0] : [0, di]) {
          for (const b of dj === 0 ? [0] : [0, dj]) {
            for (const c of dk === 0 ? [0] : [0, dk]) {
              if (a !== 0 || b !== 0 || c !== 0) conferir.push([a, b, c]);
            }
          }
        }
        lista.push({ di, dj, dk, custo: Math.hypot(di, dj, dk), conferir });
      }
    }
  }
  return lista;
}

/** Os 26 movimentos possíveis (6 faces + 12 arestas + 8 cantos). */
export const MOVIMENTOS_26: readonly Movimento[] = criarMovimentos();

// ---------------------------------------------------------------- heurísticas

const R2 = Math.SQRT2;
const R3 = Math.sqrt(3);

/**
 * Heurísticas: estimativa do custo de (i, j, k) até a chegada.
 *
 * Todas são ADMISSÍVEIS (nunca passam do custo real), o que garante que o A*
 * devolve o caminho mais curto. Quanto mais perto do custo real, menos
 * células o A* precisa expandir:
 *
 *   zero        h = 0. O A* vira o algoritmo de Dijkstra: correto, mas
 *               explora em "bolha" para todos os lados.
 *   euclidiana  distância em linha reta. Admissível, mas subestima: na grade
 *               não dá para andar em qualquer direção.
 *   octil       custo exato do caminho na grade SEM obstáculos. Com as
 *               diferenças ordenadas a ≥ b ≥ c: dá c passos de canto (√3),
 *               depois b − c de aresta (√2) e a − b retos (1):
 *                 h = √3·c + √2·(b − c) + (a − b)
 *               É a melhor estimativa admissível possível para esta grade.
 */
export function heuristica(nome: NomeHeuristica, di: number, dj: number, dk: number): number {
  if (nome === 'zero') return 0;
  const x = Math.abs(di);
  const y = Math.abs(dj);
  const z = Math.abs(dk);
  if (nome === 'euclidiana') return Math.hypot(x, y, z);
  // ordena a ≥ b ≥ c
  const a = Math.max(x, y, z);
  const c = Math.min(x, y, z);
  const b = x + y + z - a - c;
  return R3 * c + R2 * (b - c) + (a - b);
}

// ----------------------------------------------------------------------- A*

/** Item da lista aberta: célula (índice linear) com seus g e f no momento da inserção. */
interface NoAberto {
  n: number;
  g: number;
  f: number;
}

/**
 * Ordem da lista aberta: menor f primeiro. Empate em f: maior g primeiro,
 * ou seja, a célula que já andou mais (está mais perto da chegada). Isso não
 * muda o custo do caminho, mas evita expandir muitas células "empatadas".
 */
const ordemAberta = (a: NoAberto, b: NoAberto): boolean => a.f < b.f || (a.f === b.f && a.g > b.g);

export function aEstrela(
  cspace: GradeVoxels,
  largada: Indice3,
  chegada: Indice3,
  opcoes: OpcoesAEstrela = {},
): ResultadoAEstrela {
  const nomeH = opcoes.heuristica ?? 'octil';
  const maxExpansoes = opcoes.maxExpansoes ?? Infinity;
  const ordemExpansao: number[] = [];
  const falha = (motivo: MotivoAEstrela, expandidas = 0): ResultadoAEstrela => ({
    motivo,
    caminho: [],
    custo: Infinity,
    expandidas,
    ordemExpansao,
  });

  // Transitável = dentro da grade e livre no C-space.
  const livre = (i: number, j: number, k: number): boolean =>
    cspace.dentro(i, j, k) && !cspace.ocupado(i, j, k);

  if (!livre(largada.i, largada.j, largada.k)) return falha('largada-bloqueada');
  if (!livre(chegada.i, chegada.j, chegada.k)) return falha('chegada-bloqueada');

  const N = cspace.total;
  // g de cada célula (∞ = ainda não alcançada), de onde vim, e se já foi fechada.
  const g = new Float64Array(N).fill(Infinity);
  const pai = new Int32Array(N).fill(-1);
  const fechada = new Uint8Array(N);
  const h = (c: Indice3): number =>
    heuristica(nomeH, chegada.i - c.i, chegada.j - c.j, chegada.k - c.k);

  const nInicio = cspace.indice(largada.i, largada.j, largada.k);
  const nFim = cspace.indice(chegada.i, chegada.j, chegada.k);
  const aberta = new HeapMin<NoAberto>(ordemAberta);
  g[nInicio] = 0;
  aberta.inserir({ n: nInicio, g: 0, f: h(largada) });
  let expandidas = 0;

  while (aberta.tamanho > 0) {
    const atual = aberta.retirar()!;
    // O heap pode ter cópias antigas da mesma célula (inserimos de novo
    // quando o g melhora, em vez de atualizar no lugar). Pula as velhas.
    if (fechada[atual.n] === 1 || atual.g > g[atual.n]!) continue;
    fechada[atual.n] = 1;
    expandidas++;
    if (opcoes.registrarExpandidas) ordemExpansao.push(atual.n);

    // Chegou: como a heurística é consistente, o g da chegada agora é ótimo.
    if (atual.n === nFim) {
      return {
        motivo: 'ok',
        caminho: reconstruir(cspace, pai, nFim),
        custo: atual.g,
        expandidas,
        ordemExpansao,
      };
    }
    if (expandidas >= maxExpansoes) return falha('limite', expandidas);

    const c = cspace.celulaDoIndice(atual.n);
    for (const m of MOVIMENTOS_26) {
      const vi = c.i + m.di;
      const vj = c.j + m.dj;
      const vk = c.k + m.dk;
      if (!livre(vi, vj, vk)) continue;
      // Sem cortar quina: todas as células "no meio do caminho" livres.
      if (!m.conferir.every(([a, b, d]) => livre(c.i + a, c.j + b, c.k + d))) continue;

      const nv = cspace.indice(vi, vj, vk);
      if (fechada[nv] === 1) continue;
      const gNovo = atual.g + m.custo;
      if (gNovo < g[nv]!) {
        // Achamos um caminho melhor até o vizinho: anota e põe na fila.
        g[nv] = gNovo;
        pai[nv] = atual.n;
        aberta.inserir({ n: nv, g: gNovo, f: gNovo + h({ i: vi, j: vj, k: vk }) });
      }
    }
  }
  // Lista aberta vazia: tudo que dava para alcançar foi visto e a chegada não estava lá.
  return falha('sem-caminho', expandidas);
}

/** Segue os "de onde vim" da chegada até a largada e inverte. */
function reconstruir(grade: GradeVoxels, pai: Int32Array, nFim: number): Indice3[] {
  const caminho: Indice3[] = [];
  for (let n = nFim; n !== -1; n = pai[n]!) caminho.push(grade.celulaDoIndice(n));
  return caminho.reverse();
}
