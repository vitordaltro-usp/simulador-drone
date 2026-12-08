import { describe, expect, it } from 'vitest';
import {
  CONFIG_MANUAL_PADRAO,
  curvaExpo,
  empuxoDoAcelerador,
  referenciaAcro,
  referenciaAngulo,
  MANCHES_NEUTROS,
} from '../../src/control/manual';
import { paraEuler } from '../../src/core/quat';

describe('pilotagem manual', () => {
  it('acelerador: −1 → 0, 0 → hover, +1 → máximo', () => {
    expect(empuxoDoAcelerador(-1, 0.3, 0.6)).toBe(0);
    expect(empuxoDoAcelerador(0, 0.3, 0.6)).toBe(0.3);
    expect(empuxoDoAcelerador(1, 0.3, 0.6)).toBe(0.6);
  });

  it('expo mantém as pontas e suaviza o centro', () => {
    expect(curvaExpo(1, 0.5)).toBe(1);
    expect(curvaExpo(-1, 0.5)).toBe(-1);
    expect(curvaExpo(0.2, 0.5)).toBeLessThan(0.2);
  });

  it('modo ângulo: manche para frente abaixa o nariz, para a direita rola à direita', () => {
    const r = referenciaAngulo({ ...MANCHES_NEUTROS, arfagem: 1, rolagem: 1 }, 0, 0.01, 0.3, 0.6);
    const e = paraEuler(r.qRef_WB);
    expect(e.theta).toBeCloseTo(CONFIG_MANUAL_PADRAO.anguloMax, 10);
    expect(e.phi).toBeCloseTo(CONFIG_MANUAL_PADRAO.anguloMax, 10);
    // inclinado, pede mais empuxo para não afundar
    expect(r.T).toBeGreaterThan(0.3);
  });

  it('modo ângulo: guinada à direita diminui ψ', () => {
    const r = referenciaAngulo({ ...MANCHES_NEUTROS, guinada: 1 }, 0, 0.1, 0.3, 0.6);
    expect(r.psiRef).toBeLessThan(0);
  });

  it('modo acro: manches viram taxas no corpo', () => {
    const r = referenciaAcro({ ...MANCHES_NEUTROS, rolagem: 1, guinada: 1 }, 0.3, 0.6);
    expect(r.omegaRef_B.x).toBeCloseTo(CONFIG_MANUAL_PADRAO.taxasAcro.x, 10);
    expect(r.omegaRef_B.z).toBeCloseTo(-CONFIG_MANUAL_PADRAO.taxasAcro.z, 10);
    expect(r.omegaRef_B.y).toBe(0);
  });
});
