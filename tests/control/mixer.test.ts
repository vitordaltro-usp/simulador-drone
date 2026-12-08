import { describe, expect, it } from 'vitest';
import { misturar } from '../../src/control/mixer';
import { CRAZYFLIE, forcaETorque } from '../../src/physics/planar';

const p = CRAZYFLIE;
const fMax = p.empuxoMaxRotor;

describe('mixer', () => {
  it('sem saturação, devolve exatamente F e M', () => {
    const F = 0.3;
    const M = 0.001;
    const { u, saturado } = misturar(F, M, p);
    const r = forcaETorque(u, p);
    expect(saturado).toBe(false);
    expect(r.F).toBeCloseTo(F, 12);
    expect(r.M).toBeCloseTo(M, 12);
  });

  it('com empuxo alto demais, preserva o momento e corta o empuxo', () => {
    const M = 0.002;
    const { u, saturado } = misturar(10, M, p);
    expect(saturado).toBe(true);
    expect(u.fEsq).toBeLessThanOrEqual(fMax);
    expect(forcaETorque(u, p).M).toBeCloseTo(M, 12);
  });

  it('com empuxo quase zero, ainda gera o momento pedido', () => {
    const M = -0.002;
    const { u } = misturar(0, M, p);
    expect(u.fEsq).toBeGreaterThanOrEqual(0);
    expect(u.fDir).toBeGreaterThanOrEqual(0);
    expect(forcaETorque(u, p).M).toBeCloseTo(M, 12);
  });

  it('com momento impossível, limita ao máximo e mantém os rotores na faixa', () => {
    const { u, saturado } = misturar(0.3, 1, p);
    expect(saturado).toBe(true);
    expect(u.fEsq).toBeCloseTo(fMax, 12);
    expect(u.fDir).toBeCloseTo(0, 12);
  });
});
