import { describe, expect, it } from 'vitest';
import type { NomeIntegrador } from '../../src/physics/integradores';
import { CRAZYFLIE } from '../../src/physics/planar';
import { FREQ_FISICA, SimuladorPlanar } from '../../src/sim/simuladorPlanar';

function novo(integrador: NomeIntegrador = 'rk4', massaReal = CRAZYFLIE.massa) {
  return new SimuladorPlanar({
    parametros: { ...CRAZYFLIE, massa: massaReal },
    parametrosControle: { ...CRAZYFLIE },
    integrador,
  });
}

describe('controle em cascata em malha fechada', () => {
  for (const integrador of ['rk4', 'euler-semi-implicito'] as const) {
    it(`decola e para em z = 1 m (${integrador})`, () => {
      const sim = novo(integrador);
      sim.referencia = { y: 0, z: 1 };
      let zMax = 0;
      for (let i = 0; i < 5 * FREQ_FISICA; i++) {
        sim.passo();
        zMax = Math.max(zMax, sim.estado.z);
      }
      expect(sim.estado.z).toBeCloseTo(1, 2);
      expect(Math.abs(sim.estado.y)).toBeLessThan(1e-6);
      expect(zMax).toBeLessThan(1.02); // PD criticamente amortecido: sem sobressinal
    });
  }

  it('degrau lateral de 1 m: chega, acomoda e respeita a inclinação máxima', () => {
    const sim = novo();
    sim.reiniciar({ y: 0, z: 1, phi: 0, vy: 0, vz: 0, omega: 0 });
    sim.referencia = { y: 1, z: 1 };
    let phiMax = 0;
    let zMin = Infinity;
    for (let i = 0; i < 6 * FREQ_FISICA; i++) {
      sim.passo();
      phiMax = Math.max(phiMax, Math.abs(sim.estado.phi));
      zMin = Math.min(zMin, sim.estado.z);
    }
    expect(sim.estado.y).toBeCloseTo(1, 2);
    expect(sim.estado.z).toBeCloseTo(1, 2);
    expect(phiMax).toBeLessThan(sim.controle.limites.inclinacaoMax + 0.05);
    expect(zMin).toBeGreaterThan(0.85); // não perde muita altura na manobra
  });

  it('robustez: com massa real +20%, PD fica abaixo e o integrador corrige', () => {
    const zFinal = (ki: number) => {
      const sim = novo('rk4', CRAZYFLIE.massa * 1.2);
      sim.reiniciar({ y: 0, z: 1, phi: 0, vy: 0, vz: 0, omega: 0 });
      sim.controle.pidZ.ganhos.ki = ki;
      sim.avancar(15 * FREQ_FISICA);
      return sim.estado.z;
    };
    // Só PD: erro em regime = Δm·g / (m·kp) ≈ 0,2·9,81/16 ≈ 0,12 m abaixo.
    expect(zFinal(0)).toBeCloseTo(1 - (0.2 * 9.81) / 16, 2);
    expect(zFinal(6)).toBeCloseTo(1, 2);
  });

  it('é determinístico: duas execuções iguais dão o mesmo resultado bit a bit', () => {
    const a = novo();
    const b = novo();
    for (const s of [a, b]) {
      s.referencia = { y: -0.7, z: 1.4 };
      s.avancar(1000);
      s.empurrar(0.05, 0, 0.1);
      s.avancar(2000);
    }
    expect(a.estado).toEqual(b.estado);
  });

  it('volta para o lugar depois de um empurrão', () => {
    const sim = novo();
    sim.reiniciar({ y: 0, z: 1, phi: 0, vy: 0, vz: 0, omega: 0 });
    sim.empurrar(0.1, 0, 0.1);
    sim.avancar(0.3 * FREQ_FISICA);
    expect(Math.abs(sim.estado.y)).toBeGreaterThan(0.02);
    sim.avancar(5 * FREQ_FISICA);
    expect(Math.abs(sim.estado.y)).toBeLessThan(0.01);
  });
});
