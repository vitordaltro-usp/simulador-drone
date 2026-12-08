import { describe, expect, it } from 'vitest';
import { aplicarChao } from '../../src/physics/chao';
import { passo, type NomeIntegrador } from '../../src/physics/integradores';
import {
  CRAZYFLIE,
  G,
  derivada,
  deVetor,
  forcaETorque,
  paraVetor,
  type EstadoPlanar,
} from '../../src/physics/planar';

const p = CRAZYFLIE;
const INTEGRADORES: NomeIntegrador[] = ['euler-semi-implicito', 'rk4'];

function simular(
  s0: EstadoPlanar,
  F: number,
  M: number,
  integrador: NomeIntegrador,
  duracao: number,
  dt: number,
): EstadoPlanar {
  let x = paraVetor(s0);
  const f = (v: readonly number[]) => derivada([...v], F, M, p);
  const n = Math.round(duracao / dt);
  for (let i = 0; i < n; i++) x = passo(integrador, x, f, dt);
  return deVetor(x);
}

const NO_AR: EstadoPlanar = { y: 0, z: 10, phi: 0, vy: 0, vz: 0, omega: 0 };

describe('dinâmica do drone planar', () => {
  it('φ > 0 inclina o empuxo para −y (regra da mão direita em torno de +x)', () => {
    const d = derivada([0, 1, 0.3, 0, 0, 0], 1, 0, p);
    expect(d[3]).toBeLessThan(0);
  });

  it('f_esq > f_dir gera momento positivo (rotor esquerdo está em +y_B)', () => {
    expect(forcaETorque({ fEsq: 0.2, fDir: 0.1 }, p).M).toBeGreaterThan(0);
  });

  it('satura cada rotor em [0, fMax]', () => {
    const r = forcaETorque({ fEsq: 10, fDir: -1 }, p);
    expect(r.fEsq).toBe(p.empuxoMaxRotor);
    expect(r.fDir).toBe(0);
  });

  for (const integrador of INTEGRADORES) {
    describe(integrador, () => {
      it('hover: com F = m·g e M = 0 o drone não sai do lugar', () => {
        const s = simular(NO_AR, p.massa * G, 0, integrador, 10, 0.002);
        expect(Math.abs(s.z - 10)).toBeLessThan(1e-9);
        expect(Math.abs(s.y)).toBeLessThan(1e-12);
        expect(Math.abs(s.phi)).toBeLessThan(1e-12);
      });

      it('queda livre: sem empuxo, z(t) = z0 − g·t²/2', () => {
        const t = 1;
        const s = simular(NO_AR, 0, 0, integrador, t, 0.002);
        // RK4 é exato para trajetória quadrática; o semi-implícito erra O(dt).
        const tol = integrador === 'rk4' ? 1e-9 : 0.02;
        expect(s.z).toBeCloseTo(10 - (G * t * t) / 2, 0);
        expect(Math.abs(s.z - (10 - (G * t * t) / 2))).toBeLessThan(tol);
        expect(s.vz).toBeCloseTo(-G * t, 6);
      });

      it('momento constante: φ(t) = M·t² / (2·I)', () => {
        const M = 1e-5;
        const t = 0.2;
        const s = simular(NO_AR, p.massa * G, M, integrador, t, 0.001);
        const esperado = (M * t * t) / (2 * p.inercia);
        expect(s.phi).toBeCloseTo(esperado, integrador === 'rk4' ? 9 : 2);
      });
    });
  }

  it('RK4 converge com 4ª ordem e Euler semi-implícito com 1ª', () => {
    // Manobra não linear: empuxo e momento constantes, o drone gira e acelera de lado.
    // Começa na origem para o erro de arredondamento não esconder o do método.
    const inicio: EstadoPlanar = { y: 0, z: 0, phi: 0, vy: 0, vz: 0, omega: 0 };
    const F = 1.2 * p.massa * G;
    const M = 2e-5; // ≈ 1,4 rad/s²: gira quase 2 rad em 1,6 s
    const T = 1.6;
    const ref = simular(inicio, F, M, 'rk4', T, 1e-4);
    const erro = (integrador: NomeIntegrador, dt: number) => {
      const s = simular(inicio, F, M, integrador, T, dt);
      return Math.hypot(s.y - ref.y, s.z - ref.z);
    };
    const razaoRK4 = erro('rk4', 0.04) / erro('rk4', 0.02);
    const razaoEuler = erro('euler-semi-implicito', 0.04) / erro('euler-semi-implicito', 0.02);
    expect(razaoRK4).toBeGreaterThan(12); // ≈ 2⁴ = 16
    expect(razaoEuler).toBeGreaterThan(1.7); // ≈ 2¹ = 2
    expect(razaoEuler).toBeLessThan(2.5);
  });
});

describe('chão', () => {
  it('não deixa o drone atravessar z = 0 e o nivela', () => {
    const r = aplicarChao({ y: 1, z: -0.01, phi: 0.2, vy: 1, vz: -2, omega: 3 });
    expect(r.noChao).toBe(true);
    expect(r.estado).toEqual({ y: 1, z: 0, phi: 0, vy: 0, vz: 0, omega: 0 });
  });

  it('deixa decolar', () => {
    const s = { y: 0, z: 0, phi: 0, vy: 0, vz: 0.1, omega: 0 };
    expect(aplicarChao(s).noChao).toBe(false);
  });
});
