import { describe, expect, it } from 'vitest';
import { vec3 } from '../../src/core/vec3';
import { aEstrela } from '../../src/planning/aEstrela';
import {
  campoDeCustos,
  celulasDoRaio,
  melhorFronteira,
  metaNaDirecao,
} from '../../src/planning/metaDirecao';
import { GradeVoxels, ind3 } from '../../src/world/gradeVoxels';

// Grade de 1 m, origem em (0, 0, 0): o centro da célula (i, j, k) é (i+½, j+½, k+½).
const grade = (nx: number, ny: number, nz: number) =>
  new GradeVoxels({ nx, ny, nz }, 1, vec3(0, 0, 0));

describe('campo de custos (Dijkstra)', () => {
  it('dá o mesmo custo que o A* até cada célula', () => {
    const g = grade(8, 8, 2);
    for (let j = 0; j < 6; j++) {
      g.definir(4, j, 0, true);
      g.definir(4, j, 1, true);
    }
    const custos = campoDeCustos(g, ind3(0, 0, 0));
    for (const alvo of [ind3(7, 0, 0), ind3(7, 7, 1), ind3(3, 5, 0)]) {
      const r = aEstrela(g, ind3(0, 0, 0), alvo);
      expect(custos[g.indice(alvo.i, alvo.j, alvo.k)]).toBeCloseTo(r.custo, 9);
    }
  });

  it('células fechadas ficam com custo infinito', () => {
    const g = grade(6, 6, 1);
    for (let i = 0; i < 6; i++) g.definir(i, 3, 0, true);
    const custos = campoDeCustos(g, ind3(0, 0, 0));
    expect(custos[g.indice(0, 5, 0)]).toBe(Infinity);
    expect(custos[g.indice(5, 2, 0)]).toBeLessThan(Infinity);
  });
});

describe('meta na direção', () => {
  it('o raio visita as células em ordem até sair da grade', () => {
    const g = grade(10, 1, 1);
    const cel = celulasDoRaio(g, vec3(0.5, 0.5, 0.5), vec3(1, 0, 0));
    expect(cel.map((c) => g.celulaDoIndice(c.n).i)).toEqual([0, 1, 2, 3, 4, 5, 6, 7, 8, 9]);
  });

  it('pega a célula alcançável mais distante, mesmo atrás de uma parede contornável', () => {
    const g = grade(10, 5, 1);
    for (let j = 0; j < 4; j++) g.definir(5, j, 0, true); // parede com passagem em j = 4
    const pos = vec3(0.5, 1.5, 0.5);
    const custos = campoDeCustos(g, g.celulaDe(pos));
    const m = metaNaDirecao(g, custos, pos, vec3(1, 0, 0));
    expect(m.tipo).toBe('direcao');
    expect(m.celula).toEqual(ind3(9, 1, 0));
    expect(m.distancia).toBeCloseTo(8.5, 6); // entra na célula 9 em x = 9
  });

  it('se o que vem depois da parede é inalcançável, para antes dela', () => {
    const g = grade(10, 5, 1);
    for (let j = 0; j < 5; j++) g.definir(5, j, 0, true); // parede inteira
    const pos = vec3(0.5, 1.5, 0.5);
    const custos = campoDeCustos(g, g.celulaDe(pos));
    const m = metaNaDirecao(g, custos, pos, vec3(1, 0, 0));
    expect(m.celula).toEqual(ind3(4, 1, 0));
  });
});

describe('fronteira', () => {
  it('prefere a fronteira alinhada com a direção do destino', () => {
    // tudo visto livre, menos duas colunas desconhecidas: uma a leste, uma a oeste
    const g = grade(11, 3, 1);
    const desconhecidas = new Set([g.indice(0, 1, 0), g.indice(10, 1, 0)]);
    const pos = vec3(5.5, 1.5, 0.5);
    const custos = campoDeCustos(g, g.celulaDe(pos));
    const f = (dir: ReturnType<typeof vec3>) =>
      melhorFronteira(
        g,
        custos,
        pos,
        dir,
        (n) => !desconhecidas.has(n),
        (n) => desconhecidas.has(n),
      ).celula;
    expect(f(vec3(1, 0, 0))).toEqual(ind3(9, 1, 0));
    expect(f(vec3(-1, 0, 0))).toEqual(ind3(1, 1, 0));
  });

  it('com distâncias muito diferentes, a mais perto ganha', () => {
    const g = grade(21, 1, 1);
    const desconhecidas = new Set([g.indice(0, 0, 0), g.indice(20, 0, 0)]);
    const pos = vec3(3.5, 0.5, 0.5);
    const custos = campoDeCustos(g, g.celulaDe(pos));
    const m = melhorFronteira(
      g,
      custos,
      pos,
      vec3(1, 0, 0), // destino a leste, mas a fronteira leste fica a 16 m
      (n) => !desconhecidas.has(n),
      (n) => desconhecidas.has(n),
    );
    expect(m.celula).toEqual(ind3(1, 0, 0)); // 2 m + 2·π ≈ 8,3 < 16
  });

  it('sem fronteira alcançável: nenhuma', () => {
    const g = grade(5, 1, 1);
    const pos = vec3(2.5, 0.5, 0.5);
    const custos = campoDeCustos(g, g.celulaDe(pos));
    const m = melhorFronteira(
      g,
      custos,
      pos,
      vec3(1, 0, 0),
      () => true,
      () => false,
    );
    expect(m.tipo).toBe('nenhuma');
  });
});
