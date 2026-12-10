import { describe, expect, it } from 'vitest';
import { criarRng } from '../../src/core/rng';
import { PlanejadorRRT, segmentoCruza, type ConfigRRT } from '../../src/planning/rrt';

const base: ConfigRRT = {
  largura: 10,
  altura: 6,
  obstaculos: [{ xMin: 4, yMin: 0, xMax: 5, yMax: 4.5 }],
  inicio: { x: 1, y: 1 },
  destino: { x: 9, y: 1 },
  passo: 0.5,
  raioDestino: 0.4,
  viesDestino: 0.05,
  estrela: false,
  gama: 6,
};

describe('segmentoCruza', () => {
  const r = { xMin: 0, yMin: 0, xMax: 1, yMax: 1 };
  it('detecta cruzamento e ausência dele', () => {
    expect(segmentoCruza({ x: -1, y: 0.5 }, { x: 2, y: 0.5 }, r)).toBe(true);
    expect(segmentoCruza({ x: -1, y: 1.5 }, { x: 2, y: 1.5 }, r)).toBe(false);
    expect(segmentoCruza({ x: -1, y: -1 }, { x: -0.1, y: 3 }, r)).toBe(false);
    expect(segmentoCruza({ x: 0.5, y: 0.5 }, { x: 0.6, y: 0.6 }, r)).toBe(true);
  });
});

function rodar(estrela: boolean, n: number) {
  const p = new PlanejadorRRT({ ...base, estrela }, criarRng(7));
  const custos: number[] = [];
  for (let i = 0; i < n; i++) {
    p.iterar();
    custos.push(p.custoMelhor());
  }
  return { p, custos };
}

describe('RRT e RRT*', () => {
  it('acham um caminho livre de colisão contornando a parede', () => {
    for (const estrela of [false, true]) {
      const { p } = rodar(estrela, 3000);
      const cam = p.caminho();
      expect(cam.length).toBeGreaterThan(2);
      for (let i = 1; i < cam.length; i++) expect(p.livre(cam[i - 1]!, cam[i]!)).toBe(true);
      // Tem que subir acima da parede (y > 4,5) para passar.
      expect(Math.max(...cam.map((q) => q.y))).toBeGreaterThan(4.5);
    }
  });

  it('o custo do RRT* nunca piora e termina melhor que o do RRT', () => {
    const rrt = rodar(false, 3000);
    const estrela = rodar(true, 3000);
    const finitos = estrela.custos.filter(Number.isFinite);
    for (let i = 1; i < finitos.length; i++)
      expect(finitos[i]!).toBeLessThanOrEqual(finitos[i - 1]! + 1e-9);
    expect(estrela.p.custoMelhor()).toBeLessThan(rrt.p.custoMelhor());
  });

  it('o custo guardado em cada nó bate com a soma das arestas até a raiz', () => {
    const { p } = rodar(true, 1500);
    for (const n of p.nos) {
      let c = 0;
      for (let k = n; k.pai >= 0; k = p.nos[k.pai]!)
        c += Math.hypot(k.p.x - p.nos[k.pai]!.p.x, k.p.y - p.nos[k.pai]!.p.y);
      expect(n.custo).toBeCloseTo(c, 9);
    }
  });

  it('é determinístico com a mesma seed', () => {
    expect(rodar(true, 500).p.custoMelhor()).toBe(rodar(true, 500).p.custoMelhor());
  });
});
