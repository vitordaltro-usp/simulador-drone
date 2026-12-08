import { describe, expect, it } from 'vitest';
import { criarRng } from '../../src/core/rng';
import { aEstrela, heuristica, MOVIMENTOS_26 } from '../../src/planning/aEstrela';
import { HeapMin } from '../../src/planning/heapMin';
import { GradeVoxels, ind3, type Indice3 } from '../../src/world/gradeVoxels';

const grade = (nx: number, ny: number, nz: number) => new GradeVoxels({ nx, ny, nz }, 1);

/** Confere que o caminho é contínuo, só passa por células livres e não corta quina. */
function conferirCaminho(g: GradeVoxels, caminho: Indice3[]): void {
  const livre = (i: number, j: number, k: number) => g.dentro(i, j, k) && !g.ocupado(i, j, k);
  for (const c of caminho) expect(livre(c.i, c.j, c.k)).toBe(true);
  for (let n = 1; n < caminho.length; n++) {
    const a = caminho[n - 1]!;
    const b = caminho[n]!;
    const d = [b.i - a.i, b.j - a.j, b.k - a.k];
    expect(Math.max(...d.map(Math.abs))).toBe(1);
    for (const di of d[0] === 0 ? [0] : [0, d[0]!])
      for (const dj of d[1] === 0 ? [0] : [0, d[1]!])
        for (const dk of d[2] === 0 ? [0] : [0, d[2]!])
          expect(livre(a.i + di, a.j + dj, a.k + dk)).toBe(true);
  }
}

describe('heap de mínimo', () => {
  it('devolve em ordem crescente', () => {
    const h = new HeapMin<number>((a, b) => a < b);
    const rng = criarRng(1);
    const xs = Array.from({ length: 200 }, () => rng());
    xs.forEach((x) => h.inserir(x));
    const saida: number[] = [];
    while (h.tamanho > 0) saida.push(h.retirar()!);
    expect(saida).toEqual([...xs].sort((a, b) => a - b));
    expect(h.retirar()).toBeUndefined();
  });
});

describe('heurísticas', () => {
  it('há 26 movimentos com custos 1, √2 e √3', () => {
    expect(MOVIMENTOS_26).toHaveLength(26);
    const custos = MOVIMENTOS_26.map((m) => m.custo.toFixed(4));
    expect(custos.filter((c) => c === '1.0000')).toHaveLength(6);
    expect(custos.filter((c) => c === Math.SQRT2.toFixed(4))).toHaveLength(12);
    expect(custos.filter((c) => c === Math.sqrt(3).toFixed(4))).toHaveLength(8);
  });

  it('octil é consistente: h(n) ≤ custo(n→m) + h(m) para todo movimento', () => {
    const rng = criarRng(2);
    for (let t = 0; t < 500; t++) {
      const d = [0, 0, 0].map(() => Math.floor(rng() * 21) - 10) as [number, number, number];
      for (const nome of ['octil', 'euclidiana'] as const) {
        const hn = heuristica(nome, ...d);
        for (const m of MOVIMENTOS_26) {
          const hm = heuristica(nome, d[0] - m.di, d[1] - m.dj, d[2] - m.dk);
          expect(hn).toBeLessThanOrEqual(m.custo + hm + 1e-12);
        }
      }
    }
  });

  it('octil ≥ euclidiana (mais informada)', () => {
    expect(heuristica('octil', 3, 1, 0)).toBeGreaterThan(heuristica('euclidiana', 3, 1, 0));
    expect(heuristica('octil', 2, 2, 2)).toBeCloseTo(heuristica('euclidiana', 2, 2, 2));
  });
});

describe('A*', () => {
  it('em grade vazia o custo é exatamente a distância octil', () => {
    const g = grade(10, 8, 5);
    const r = aEstrela(g, ind3(0, 0, 0), ind3(9, 5, 2));
    expect(r.motivo).toBe('ok');
    expect(r.custo).toBeCloseTo(heuristica('octil', 9, 5, 2), 10);
    expect(r.caminho[0]).toEqual(ind3(0, 0, 0));
    expect(r.caminho.at(-1)).toEqual(ind3(9, 5, 2));
    // com a heurística exata, só expande células do próprio caminho
    expect(r.expandidas).toBe(r.caminho.length);
  });

  it('largada = chegada: caminho de uma célula e custo 0', () => {
    const r = aEstrela(grade(3, 3, 3), ind3(1, 1, 1), ind3(1, 1, 1));
    expect(r.caminho).toEqual([ind3(1, 1, 1)]);
    expect(r.custo).toBe(0);
  });

  it('contorna uma parede pelo buraco', () => {
    const g = grade(7, 7, 1);
    for (let j = 0; j < 7; j++) if (j !== 5) g.definir(3, j, 0, true);
    const r = aEstrela(g, ind3(0, 0, 0), ind3(6, 0, 0));
    expect(r.motivo).toBe('ok');
    expect(r.caminho.some((c) => c.i === 3 && c.j === 5)).toBe(true);
    conferirCaminho(g, r.caminho);
  });

  it('não corta quina: dois blocos encostados na diagonal fecham a passagem', () => {
    // . #
    // # .   de (0,0) para (1,1): a diagonal passaria espremida entre os blocos
    const g = grade(2, 2, 1);
    g.definir(1, 0, 0, true);
    g.definir(0, 1, 0, true);
    expect(aEstrela(g, ind3(0, 0, 0), ind3(1, 1, 0)).motivo).toBe('sem-caminho');
  });

  it('informa largada/chegada bloqueadas e mapa sem saída', () => {
    const g = grade(5, 5, 5);
    g.definir(0, 0, 0, true);
    expect(aEstrela(g, ind3(0, 0, 0), ind3(4, 4, 4)).motivo).toBe('largada-bloqueada');
    expect(aEstrela(g, ind3(4, 4, 4), ind3(0, 0, 0)).motivo).toBe('chegada-bloqueada');
    // gaiola em volta de (2, 2, 2)
    for (const m of MOVIMENTOS_26) g.definir(2 + m.di, 2 + m.dj, 2 + m.dk, true);
    expect(aEstrela(g, ind3(2, 2, 2), ind3(4, 4, 4)).motivo).toBe('sem-caminho');
  });

  it('para no limite de expansões', () => {
    const r = aEstrela(grade(20, 20, 5), ind3(0, 0, 0), ind3(19, 19, 4), {
      heuristica: 'zero',
      maxExpansoes: 50,
    });
    expect(r.motivo).toBe('limite');
    expect(r.expandidas).toBe(50);
  });

  it('é ótimo: mesmo custo que o Dijkstra (h = 0) em mapas aleatórios', () => {
    const rng = criarRng(42);
    for (let t = 0; t < 30; t++) {
      const g = grade(12, 12, 4);
      for (let n = 0; n < g.total; n++) if (rng() < 0.3) g.celulas[n] = 1;
      const a = ind3(0, 0, 0);
      const b = ind3(11, 11, 3);
      g.definir(a.i, a.j, a.k, false);
      g.definir(b.i, b.j, b.k, false);
      const dijkstra = aEstrela(g, a, b, { heuristica: 'zero' });
      for (const nome of ['octil', 'euclidiana'] as const) {
        const r = aEstrela(g, a, b, { heuristica: nome });
        expect(r.motivo).toBe(dijkstra.motivo);
        if (r.motivo === 'ok') {
          expect(r.custo).toBeCloseTo(dijkstra.custo, 9);
          expect(r.expandidas).toBeLessThanOrEqual(dijkstra.expandidas);
          conferirCaminho(g, r.caminho);
        }
      }
    }
  });

  it('heurística melhor expande menos: octil < euclidiana < zero', () => {
    const g = grade(30, 30, 6);
    for (let j = 0; j < 25; j++) for (let k = 0; k < 6; k++) g.definir(15, j, k, true);
    const n = (h: 'octil' | 'euclidiana' | 'zero') =>
      aEstrela(g, ind3(2, 2, 1), ind3(28, 3, 1), { heuristica: h }).expandidas;
    expect(n('octil')).toBeLessThan(n('euclidiana'));
    expect(n('euclidiana')).toBeLessThan(n('zero'));
  });

  it('registra a ordem de expansão quando pedido', () => {
    const r = aEstrela(grade(5, 5, 1), ind3(0, 0, 0), ind3(4, 0, 0), {
      registrarExpandidas: true,
    });
    expect(r.ordemExpansao).toHaveLength(r.expandidas);
    expect(r.ordemExpansao[0]).toBe(0);
  });
});
