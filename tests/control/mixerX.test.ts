import { describe, expect, it } from 'vitest';
import { vec3 } from '../../src/core/vec3';
import { misturarX } from '../../src/control/mixerX';
import { CRAZYFLIE_3D, empuxoETorque, empuxoMaxMotor, G } from '../../src/physics/quadricoptero';

const p = CRAZYFLIE_3D;
const fMax = empuxoMaxMotor(p);
const mix = (T: number, tx: number, ty: number, tz: number) =>
  misturarX(T, vec3(tx, ty, tz), p.braco, p.kappa, fMax);

describe('mixer Quad X', () => {
  it('é a inversa exata da física quando não satura', () => {
    const T = p.massa * G;
    const tau = vec3(2e-4, -1.5e-4, 3e-5);
    const { f, saturado } = mix(T, tau.x, tau.y, tau.z);
    expect(saturado).toBe(false);
    const ida = empuxoETorque(f, p);
    expect(ida.T).toBeCloseTo(T, 12);
    expect(ida.tau_B.x).toBeCloseTo(tau.x, 12);
    expect(ida.tau_B.y).toBeCloseTo(tau.y, 12);
    expect(ida.tau_B.z).toBeCloseTo(tau.z, 12);
  });

  it('hover: os quatro motores iguais a m·g/4', () => {
    const { f } = mix(p.massa * G, 0, 0, 0);
    for (const fi of f) expect(fi).toBeCloseTo((p.massa * G) / 4, 12);
  });

  it('nunca sai de [0, f_max]', () => {
    for (const [T, tx, ty, tz] of [
      [0, 1e-3, 0, 0],
      [1, 0, 0, 0],
      [0.3, 0.01, -0.01, 0.01],
      [0.05, 0, 0, -0.01],
    ] as const) {
      for (const fi of mix(T, tx, ty, tz).f) {
        expect(fi).toBeGreaterThanOrEqual(-1e-15);
        expect(fi).toBeLessThanOrEqual(fMax + 1e-15);
      }
    }
  });

  it('prioridade: rolagem preservada, empuxo total sacrificado', () => {
    // perto do máximo, pedir rolagem: o empuxo total cai, a rolagem não
    const tx = 2e-3;
    const { f, saturado } = mix(4 * fMax, tx, 0, 0);
    expect(saturado).toBe(true);
    const ida = empuxoETorque(f, p);
    expect(ida.tau_B.x).toBeCloseTo(tx, 10);
    expect(ida.T).toBeLessThan(4 * fMax);
  });

  it('prioridade: guinada é a primeira a ser cortada', () => {
    const ty = 8e-3;
    const { f, fracaoGuinada } = mix(p.massa * G, 0, ty, 1e-3);
    expect(fracaoGuinada).toBeLessThan(1);
    expect(empuxoETorque(f, p).tau_B.y).toBeCloseTo(ty, 10);
  });

  it('rolagem impossível é reduzida mantendo a proporção entre rolagem e arfagem', () => {
    const { f } = mix(p.massa * G, 0.02, 0.01, 0);
    const ida = empuxoETorque(f, p);
    expect(ida.tau_B.x / ida.tau_B.y).toBeCloseTo(2, 10);
  });
});
