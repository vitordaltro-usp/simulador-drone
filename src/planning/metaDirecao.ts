import { normalizar, dot, somaEscalada, sub, type Vec3 } from '../core/vec3';
import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { MOVIMENTOS_26 } from './aEstrela';
import { HeapMin } from './heapMin';

/**
 * Fase extra: escolher para onde ir quando só se sabe a DIREÇÃO do destino
 * (D15–D17).
 *
 * O drone não sabe a distância até o destino, então não dá para passar a
 * chegada ao A*. Em vez disso, a cada tanto escolhemos uma META VIRTUAL e o
 * navegador da Fase 6 (A* + minimum snap, desconhecido = livre) leva o
 * drone até ela:
 *
 *   1. Campo de custos: um Dijkstra a partir do drone no C-space (as mesmas
 *      regras de movimento do A*) dá o custo até TODAS as células. Com
 *      2 400 células isso leva menos de 1 ms.
 *
 *   2. Meta na direção: andamos pelo raio que sai do drone na direção do
 *      destino até a borda da arena. Das células do raio que o drone
 *      consegue alcançar (custo finito), fica a MAIS DISTANTE. Todo raio da
 *      bússola passa pelo destino, então ir "o mais longe possível na
 *      direção" sempre passa por ele (ou perto dele) e o marcador aparece
 *      no sensor no caminho. Como o desconhecido conta como livre, o
 *      caminho até lá costuma atravessar o que ainda não foi visto: isso é
 *      explorar.
 *
 *   3. Fronteira (reserva): se a meta na direção fica colada no drone
 *      (tudo o que vem depois está fechado por paredes já vistas), vamos à
 *      melhor FRONTEIRA: célula já vista livre, alcançável, vizinha de uma
 *      célula desconhecida. Nota = custo do caminho + peso × ângulo entre a
 *      direção da fronteira e a do destino. Perto e alinhada ganha.
 *
 * Tudo aqui lê só o mapa de crença (o C-space e o estado de cada célula).
 */

export interface OpcoesMetaDirecao {
  /** abaixo desta distância do drone, a meta na direção "não serve", m */
  distanciaMinima: number;
  /** peso do ângulo na nota da fronteira, m por radiano */
  pesoAngulo: number;
}

export const OPCOES_META_PADRAO: OpcoesMetaDirecao = {
  distanciaMinima: 1,
  pesoAngulo: 2,
};

export type TipoMeta = 'direcao' | 'fronteira' | 'nenhuma';

export interface MetaVirtual {
  tipo: TipoMeta;
  celula: Indice3 | null;
  /** distância do drone até a meta ao longo do raio (tipo direção), m */
  distancia: number;
  /** custo do caminho até a meta, m */
  custo: number;
}

/**
 * Dijkstra a partir de `largada` no C-space: custo (em células, passo reto
 * = 1) até cada célula; ∞ = inalcançável. Mesmos 26 vizinhos e mesma regra
 * de "não cortar quina" do A* (aEstrela.ts).
 */
export function campoDeCustos(cspace: GradeVoxels, largada: Indice3): Float64Array {
  const N = cspace.total;
  const g = new Float64Array(N).fill(Infinity);
  const livre = (i: number, j: number, k: number): boolean =>
    cspace.dentro(i, j, k) && !cspace.ocupado(i, j, k);
  if (!livre(largada.i, largada.j, largada.k)) return g;
  const aberta = new HeapMin<{ n: number; g: number }>((a, b) => a.g < b.g);
  const n0 = cspace.indice(largada.i, largada.j, largada.k);
  g[n0] = 0;
  aberta.inserir({ n: n0, g: 0 });
  while (aberta.tamanho > 0) {
    const atual = aberta.retirar()!;
    if (atual.g > g[atual.n]!) continue; // cópia velha no heap
    const c = cspace.celulaDoIndice(atual.n);
    for (const m of MOVIMENTOS_26) {
      const vi = c.i + m.di;
      const vj = c.j + m.dj;
      const vk = c.k + m.dk;
      if (!livre(vi, vj, vk)) continue;
      if (!m.conferir.every(([a, b, d]) => livre(c.i + a, c.j + b, c.k + d))) continue;
      const nv = cspace.indice(vi, vj, vk);
      const gNovo = atual.g + m.custo;
      if (gNovo < g[nv]!) {
        g[nv] = gNovo;
        aberta.inserir({ n: nv, g: gNovo });
      }
    }
  }
  return g;
}

/**
 * Células do raio que sai de `origem_W` na direção `dir` (unitária), até
 * sair da grade, em ordem, sem repetição, com a distância de cada uma.
 * Amostra a cada 1/4 de célula (basta para não pular células numa grade
 * de voxels; o raio não precisa ser exato aqui).
 */
export function celulasDoRaio(
  grade: GradeVoxels,
  origem_W: Vec3,
  dir: Vec3,
): { n: number; distancia: number }[] {
  const passo = grade.resolucao / 4;
  const saida: { n: number; distancia: number }[] = [];
  let ultima = -1;
  for (let s = 0; ; s += passo) {
    const c = grade.celulaDe(somaEscalada(origem_W, dir, s));
    if (!grade.dentro(c.i, c.j, c.k)) break;
    const n = grade.indice(c.i, c.j, c.k);
    if (n !== ultima) saida.push({ n, distancia: s });
    ultima = n;
  }
  return saida;
}

/** A célula alcançável mais distante ao longo da direção. */
export function metaNaDirecao(
  cspace: GradeVoxels,
  custos: Float64Array,
  pos_W: Vec3,
  dir: Vec3,
): MetaVirtual {
  let melhor: MetaVirtual = { tipo: 'nenhuma', celula: null, distancia: 0, custo: Infinity };
  for (const { n, distancia } of celulasDoRaio(cspace, pos_W, dir)) {
    const g = custos[n]!;
    if (!Number.isFinite(g)) continue;
    melhor = {
      tipo: 'direcao',
      celula: cspace.celulaDoIndice(n),
      distancia,
      custo: g * cspace.resolucao,
    };
  }
  return melhor;
}

/**
 * Melhor fronteira: célula vista livre (`vistaLivre`), alcançável, dentro
 * dos níveis de altura `kMin`…`kMax`, com pelo menos uma das 4 vizinhas de
 * lado desconhecida (`desconhecida`). Nota = custo (m) + pesoAngulo ×
 * ângulo até a direção do destino (rad). `excluir` = células já tentadas
 * sem sucesso.
 */
export function melhorFronteira(
  cspace: GradeVoxels,
  custos: Float64Array,
  pos_W: Vec3,
  dir: Vec3,
  vistaLivre: (n: number) => boolean,
  desconhecida: (n: number) => boolean,
  opcoes: OpcoesMetaDirecao = OPCOES_META_PADRAO,
  excluir: ReadonlySet<number> = new Set(),
  kMin = 0,
  kMax = Infinity,
): MetaVirtual {
  const g = cspace;
  // Só vizinhas de LADO contam: o LIDAR (±25°) sempre deixa buracos
  // desconhecidos acima e abaixo, perto das paredes. Contar essas
  // "fronteiras de teto e chão" faz o drone subir e descer à toa.
  const VIZ = [
    [1, 0, 0],
    [-1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
  ] as const;
  let melhor: MetaVirtual = { tipo: 'nenhuma', celula: null, distancia: 0, custo: Infinity };
  let notaMelhor = Infinity;
  for (let n = 0; n < g.total; n++) {
    const custo = custos[n]!;
    if (!Number.isFinite(custo) || custo === 0 || excluir.has(n) || !vistaLivre(n)) continue;
    const c = g.celulaDoIndice(n);
    if (c.k < kMin || c.k > kMax) continue;
    const fronteira = VIZ.some(([a, b, d]) => {
      const i = c.i + a;
      const j = c.j + b;
      const k = c.k + d;
      return g.dentro(i, j, k) && desconhecida(g.indice(i, j, k));
    });
    if (!fronteira) continue;
    const ida = normalizar(sub(g.centro(c), pos_W));
    const angulo = Math.acos(Math.min(1, Math.max(-1, dot(ida, dir))));
    const custoM = custo * g.resolucao;
    const nota = custoM + opcoes.pesoAngulo * angulo;
    if (nota < notaMelhor) {
      notaMelhor = nota;
      melhor = { tipo: 'fronteira', celula: c, distancia: 0, custo: custoM };
    }
  }
  return melhor;
}
