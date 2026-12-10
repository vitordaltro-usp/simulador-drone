/**
 * RRT e RRT* em 2D, para a página de conceitos (conceitos.html).
 *
 * O simulador NÃO usa estes planejadores: ele usa A* na grade de voxels
 * (ADR-015). Eles estão aqui para comparar a família "por amostragem" com a
 * família "por busca em grade", com o mesmo cuidado do resto do núcleo
 * (TS puro, RNG com seed, testes em tests/planning/rrt.test.ts).
 *
 * RRT (LaValle, 1998): repete
 *   1. sorteia um ponto q_rand no espaço livre (às vezes, o próprio destino);
 *   2. acha o nó da árvore mais perto, q_near;
 *   3. anda de q_near em direção a q_rand no máximo `passo` metros: q_new;
 *   4. se o segmento q_near → q_new não bate em nada, q_new entra na árvore
 *      com pai q_near.
 * Acha um caminho rápido em espaços grandes, mas torto, e não melhora com o tempo.
 *
 * RRT* (Karaman & Frazzoli, 2011) muda o passo 4:
 *   4a. entre os nós a até `r` de q_new, escolhe como pai o que dá o MENOR
 *       custo da raiz até q_new (não necessariamente o mais perto);
 *   4b. "religa": para cada vizinho, se passar por q_new deixa o caminho
 *       dele mais curto, troca o pai dele para q_new.
 * Com mais amostras, o custo converge para o ótimo (assintoticamente ótimo).
 */

export interface Ponto2 {
  x: number;
  y: number;
}

/** Retângulo alinhado aos eixos (obstáculo). */
export interface Retangulo2 {
  xMin: number;
  yMin: number;
  xMax: number;
  yMax: number;
}

export interface ConfigRRT {
  largura: number;
  altura: number;
  obstaculos: readonly Retangulo2[];
  inicio: Ponto2;
  destino: Ponto2;
  /** distância máxima de cada extensão, m */
  passo: number;
  /** chegou se ficar a menos disso do destino, m */
  raioDestino: number;
  /** probabilidade de sortear o próprio destino */
  viesDestino: number;
  /** true = RRT*, false = RRT */
  estrela: boolean;
  /** constante γ do raio de vizinhança do RRT*: r = min(γ·√(ln n / n), passo·3) */
  gama: number;
}

export interface NoRRT {
  p: Ponto2;
  pai: number;
  custo: number;
}

const dist = (a: Ponto2, b: Ponto2) => Math.hypot(a.x - b.x, a.y - b.y);

/** O segmento a→b cruza o retângulo? (teste de lajes, Liang–Barsky) */
export function segmentoCruza(a: Ponto2, b: Ponto2, r: Retangulo2): boolean {
  let t0 = 0;
  let t1 = 1;
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const testes: [number, number][] = [
    [-dx, a.x - r.xMin],
    [dx, r.xMax - a.x],
    [-dy, a.y - r.yMin],
    [dy, r.yMax - a.y],
  ];
  for (const [p, q] of testes) {
    if (p === 0) {
      if (q < 0) return false;
    } else {
      const t = q / p;
      if (p < 0) {
        if (t > t1) return false;
        if (t > t0) t0 = t;
      } else {
        if (t < t0) return false;
        if (t < t1) t1 = t;
      }
    }
  }
  return true;
}

export class PlanejadorRRT {
  readonly nos: NoRRT[];
  /** índice do melhor nó dentro do raio do destino (−1 = ainda não chegou) */
  melhor = -1;
  amostras = 0;
  /** iteração em que achou o primeiro caminho */
  primeiroCaminho = -1;

  constructor(
    readonly cfg: ConfigRRT,
    private readonly rng: () => number,
  ) {
    this.nos = [{ p: { ...cfg.inicio }, pai: -1, custo: 0 }];
  }

  livre(a: Ponto2, b: Ponto2): boolean {
    return this.cfg.obstaculos.every((r) => !segmentoCruza(a, b, r));
  }

  private maisProximo(q: Ponto2): number {
    let melhor = 0;
    let d = Infinity;
    this.nos.forEach((n, i) => {
      const di = dist(n.p, q);
      if (di < d) {
        d = di;
        melhor = i;
      }
    });
    return melhor;
  }

  /** Raio de vizinhança do RRT* (encolhe conforme a árvore cresce). */
  raio(): number {
    const n = this.nos.length + 1;
    return Math.min(this.cfg.gama * Math.sqrt(Math.log(n) / n), this.cfg.passo * 3);
  }

  /** Uma iteração. Devolve o índice do nó novo, ou −1 se a extensão bateu. */
  iterar(): number {
    const c = this.cfg;
    this.amostras++;
    const qRand =
      this.rng() < c.viesDestino
        ? { ...c.destino }
        : { x: this.rng() * c.largura, y: this.rng() * c.altura };
    const iNear = this.maisProximo(qRand);
    const near = this.nos[iNear]!;
    const d = dist(near.p, qRand);
    if (d < 1e-9) return -1;
    const k = Math.min(1, c.passo / d);
    const qNew = { x: near.p.x + (qRand.x - near.p.x) * k, y: near.p.y + (qRand.y - near.p.y) * k };
    if (!this.livre(near.p, qNew)) return -1;

    let pai = iNear;
    let custo = near.custo + dist(near.p, qNew);
    let vizinhos: number[] = [];
    if (c.estrela) {
      const r = this.raio();
      vizinhos = this.nos.flatMap((n, i) => (dist(n.p, qNew) <= r ? [i] : []));
      // 4a. melhor pai
      for (const i of vizinhos) {
        const n = this.nos[i]!;
        const ci = n.custo + dist(n.p, qNew);
        if (ci < custo && this.livre(n.p, qNew)) {
          pai = i;
          custo = ci;
        }
      }
    }
    const iNovo = this.nos.length;
    this.nos.push({ p: qNew, pai, custo });

    if (c.estrela) {
      // 4b. religar
      for (const i of vizinhos) {
        if (i === pai) continue;
        const n = this.nos[i]!;
        const ci = custo + dist(qNew, n.p);
        if (ci < n.custo && this.livre(qNew, n.p)) {
          n.pai = iNovo;
          this.propagarCusto(i, ci - n.custo);
        }
      }
    }
    this.atualizarMelhor();
    return iNovo;
  }

  /** Ao religar, o custo do nó e de todos os descendentes cai pelo mesmo delta. */
  private propagarCusto(raiz: number, delta: number): void {
    const filhos = new Map<number, number[]>();
    this.nos.forEach((n, i) => {
      if (n.pai >= 0) (filhos.get(n.pai) ?? filhos.set(n.pai, []).get(n.pai)!).push(i);
    });
    const pilha = [raiz];
    while (pilha.length) {
      const i = pilha.pop()!;
      this.nos[i]!.custo += delta;
      pilha.push(...(filhos.get(i) ?? []));
    }
  }

  private atualizarMelhor(): void {
    const c = this.cfg;
    let melhor = -1;
    let custo = Infinity;
    this.nos.forEach((n, i) => {
      const fim = n.custo + dist(n.p, c.destino);
      if (dist(n.p, c.destino) <= c.raioDestino && fim < custo) {
        melhor = i;
        custo = fim;
      }
    });
    if (melhor >= 0 && this.primeiroCaminho < 0) this.primeiroCaminho = this.amostras;
    this.melhor = melhor;
  }

  /** Custo do melhor caminho até o destino (∞ se ainda não chegou). */
  custoMelhor(): number {
    if (this.melhor < 0) return Infinity;
    const n = this.nos[this.melhor]!;
    return n.custo + dist(n.p, this.cfg.destino);
  }

  /** Caminho do início ao destino pelo melhor nó (vazio se ainda não chegou). */
  caminho(): Ponto2[] {
    if (this.melhor < 0) return [];
    const pts: Ponto2[] = [{ ...this.cfg.destino }];
    for (let i = this.melhor; i >= 0; i = this.nos[i]!.pai) pts.push(this.nos[i]!.p);
    return pts.reverse();
  }
}
