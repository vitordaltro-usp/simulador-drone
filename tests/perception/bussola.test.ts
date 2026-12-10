import { describe, expect, it } from 'vitest';
import { dot, norma, vec3 } from '../../src/core/vec3';
import { Bussola } from '../../src/perception/bussola';
import { GradeVoxels } from '../../src/world/gradeVoxels';

describe('bússola e marcador do destino', () => {
  const destino = vec3(4, 3, 1);

  it('dá só a direção (unitária) até o destino', () => {
    const b = new Bussola(destino);
    const d = b.direcao(vec3(0, 0, 1));
    expect(norma(d)).toBeCloseTo(1, 12);
    expect(d.x).toBeCloseTo(0.8, 12);
    expect(d.y).toBeCloseTo(0.6, 12);
  });

  it('com ruído, o erro de ângulo tem o σ pedido', () => {
    const b = new Bussola(destino, { ruidoGraus: 5 }, 3);
    const certo = new Bussola(destino).direcao(vec3(0, 0, 1));
    let soma2 = 0;
    const n = 4000;
    for (let i = 0; i < n; i++) {
      const ang = Math.acos(Math.min(1, dot(b.direcao(vec3(0, 0, 1)), certo)));
      soma2 += ang * ang;
    }
    // ângulo total = |erro 1D| gaussiano: E[ang²] = σ²
    expect(Math.sqrt(soma2 / n) * (180 / Math.PI)).toBeGreaterThan(4.5);
    expect(Math.sqrt(soma2 / n) * (180 / Math.PI)).toBeLessThan(5.5);
  });

  it('o marcador aparece só dentro do alcance e sem parede no meio', () => {
    const mundo = new GradeVoxels({ nx: 20, ny: 4, nz: 4 }, 0.5, vec3(0, 0, 0));
    const alvo = mundo.centro({ i: 18, j: 1, k: 1 });
    const b = new Bussola(alvo, { alcanceMarcador: 6 });
    expect(b.marcador(mundo.centro({ i: 1, j: 1, k: 1 }), mundo)).toBeNull(); // 8,5 m
    expect(b.marcador(mundo.centro({ i: 8, j: 1, k: 1 }), mundo)).toEqual(alvo); // 5 m
    mundo.definir(12, 1, 1, true);
    expect(b.marcador(mundo.centro({ i: 8, j: 1, k: 1 }), mundo)).toBeNull(); // parede
  });
});
