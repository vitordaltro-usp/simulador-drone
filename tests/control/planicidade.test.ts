import { describe, expect, it } from 'vitest';
import { aceleracaoArrasto, atitudeDeEmpuxo, taxaDePlanicidade } from '../../src/control/cascata3d';
import { conj, deEixoAngulo, IDENTIDADE, log, mul } from '../../src/core/quat';
import { EZ, norma, normalizar, soma, vec3 } from '../../src/core/vec3';
import { CRAZYFLIE_3D, G } from '../../src/physics/quadricoptero';
import { gerarTrajetoria } from '../../src/planning/trajetoria';

describe('taxaDePlanicidade (feedforward de taxa angular)', () => {
  it('pairando sem jerk: zero', () => {
    expect(norma(taxaDePlanicidade(IDENTIDADE, G, vec3(0, 0, 0), 0))).toBe(0);
    expect(norma(taxaDePlanicidade(IDENTIDADE, G, undefined, 0))).toBe(0);
  });

  it('jerk para a frente (+x) nivelado: arfagem positiva (q > 0), nariz para baixo', () => {
    // FLU: girar em torno de +y do corpo leva o empuxo (z) para +x.
    const w = taxaDePlanicidade(IDENTIDADE, G, vec3(2, 0, 0));
    expect(w.y).toBeCloseTo(2 / G, 12);
    expect(w.x).toBeCloseTo(0, 12);
  });

  it('guinada: r = ψ̇ quando nivelado', () => {
    expect(taxaDePlanicidade(IDENTIDADE, G, undefined, 0.7).z).toBeCloseTo(0.7, 12);
  });

  it('bate com a derivada numérica da atitude ao longo de uma trajetória', () => {
    const tr = gerarTrajetoria(
      [vec3(0, 0, 1), vec3(2, 1, 1.5), vec3(1, 3, 1), vec3(-1, 2, 1.2)],
      [1.2, 1.5, 1.3],
    );
    const psi = 0.3; // rumo fixo: só p e q vêm do jerk
    const atitude = (t: number) =>
      atitudeDeEmpuxo(normalizar(soma(tr.derivada(t, 2), vec3(0, 0, G))), psi);
    const h = 1e-5;
    for (let t = 0.2; t < tr.duracao - 0.2; t += 0.37) {
      const q = atitude(t);
      // ω_B ≈ log(q* ⊗ q(t + h)) / h
      const wNum = log(mul(conj(q), atitude(t + h)));
      const aT = norma(soma(tr.derivada(t, 2), vec3(0, 0, G)));
      const w = taxaDePlanicidade(q, aT, tr.derivada(t, 3));
      expect(w.x).toBeCloseTo(wNum.x / h, 3);
      expect(w.y).toBeCloseTo(wNum.y / h, 3);
    }
  });
});

describe('aceleracaoArrasto', () => {
  it('nivelado a 1 m/s para a frente: c_x/m', () => {
    const p = CRAZYFLIE_3D;
    const a = aceleracaoArrasto(IDENTIDADE, vec3(1, 0, 0), p);
    expect(a.x).toBeCloseTo(p.arrasto.x / p.massa, 12);
    expect(a.y).toBeCloseTo(0, 12);
  });
  it('não depende da guinada (c_x = c_y)', () => {
    const p = CRAZYFLIE_3D;
    const a = aceleracaoArrasto(deEixoAngulo(EZ, 1), vec3(1, 2, 0), p);
    expect(a.x).toBeCloseTo(p.arrasto.x / p.massa, 12);
    expect(a.y).toBeCloseTo((2 * p.arrasto.y) / p.massa, 12);
  });
});
