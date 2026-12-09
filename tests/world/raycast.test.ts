import { describe, expect, it } from 'vitest';
import { normalizar, vec3 } from '../../src/core/vec3';
import { GradeVoxels } from '../../src/world/gradeVoxels';
import { lancarRaio, percorrerRaio } from '../../src/world/raycast';

// Grade 10 × 10 × 4 de 0,5 m, origem em (0, 0, 0) para as contas ficarem fáceis.
const grade = () => new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5, vec3(0, 0, 0));

describe('percurso de raio (Amanatides & Woo)', () => {
  it('ao longo de x visita as células em ordem, com o t de entrada certo', () => {
    const g = grade();
    const visitas: [number, number][] = [];
    percorrerRaio(g, vec3(0.1, 0.25, 0.25), vec3(1, 0, 0), 1.6, (n, t) => {
      visitas.push([g.celulaDoIndice(n).i, t]);
      return true;
    });
    expect(visitas.map((v) => v[0])).toEqual([0, 1, 2, 3]);
    expect(visitas[1]![1]).toBeCloseTo(0.4);
    expect(visitas[3]![1]).toBeCloseTo(1.4);
  });

  it('na diagonal não pula células (cada passo muda um só índice)', () => {
    const g = grade();
    const cel: { i: number; j: number; k: number }[] = [];
    percorrerRaio(g, vec3(0.1, 0.2, 0.3), normalizar(vec3(1, 0.7, 0.3)), 10, (n) => {
      cel.push(g.celulaDoIndice(n));
      return true;
    });
    for (let a = 1; a < cel.length; a++) {
      const d =
        Math.abs(cel[a]!.i - cel[a - 1]!.i) +
        Math.abs(cel[a]!.j - cel[a - 1]!.j) +
        Math.abs(cel[a]!.k - cel[a - 1]!.k);
      expect(d).toBe(1);
    }
    // e termina na borda da grade
    const ultima = cel.at(-1)!;
    expect(ultima.i === 9 || ultima.j === 9 || ultima.k === 3).toBe(true);
  });

  it('origem fora da grade: começa onde o raio entra', () => {
    const g = grade();
    const visitas: number[] = [];
    percorrerRaio(g, vec3(-1, 0.25, 0.25), vec3(1, 0, 0), 1.9, (n) => {
      visitas.push(g.celulaDoIndice(n).i);
      return true;
    });
    expect(visitas).toEqual([0, 1]);
  });
});

describe('lançar raio no mundo', () => {
  it('acha a face da parede, o chão e o "nada"', () => {
    const g = grade();
    g.definir(6, 2, 1, true); // caixa x ∈ [3, 3,5]
    const o = vec3(0.75, 1.25, 0.75);
    const parede = lancarRaio(g, o, vec3(1, 0, 0), 10);
    expect(parede.tipo).toBe('parede');
    expect(parede.distancia).toBeCloseTo(2.25);

    const chao = lancarRaio(g, o, normalizar(vec3(1, 0, -1)), 10);
    expect(chao.tipo).toBe('chao');
    expect(chao.distancia).toBeCloseTo(0.75 * Math.SQRT2);

    const nada = lancarRaio(g, o, vec3(0, 1, 0), 2);
    expect(nada).toEqual({ distancia: 2, tipo: 'nada' });
  });

  it('a parede além do alcance não conta', () => {
    const g = grade();
    g.definir(6, 2, 1, true);
    expect(lancarRaio(g, vec3(0.75, 1.25, 0.75), vec3(1, 0, 0), 2).tipo).toBe('nada');
  });
});
