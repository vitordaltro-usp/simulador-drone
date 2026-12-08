import { describe, expect, it } from 'vitest';
import { exp, girar, IDENTIDADE, normaQ, quat } from '../../src/core/quat';
import { EZ, norma, sub, vec3, ZERO } from '../../src/core/vec3';
import { aplicarChao3D } from '../../src/physics/chao';
import type { NomeIntegrador } from '../../src/physics/integradores';
import {
  CRAZYFLIE_3D,
  derivadaQuad,
  deVetorQuad,
  empuxoETorque,
  empuxoMaxMotor,
  energiaRotacao,
  estadoHover,
  estadoInicialQuad,
  G,
  momentoAngular_W,
  omegaParaEmpuxo,
  passoQuad,
  type EntradaQuad,
  type EstadoQuad,
  type ParametrosQuad,
  type Quatro,
} from '../../src/physics/quadricoptero';
import referencia from '../fixtures/referencia_quad.json';

const p = CRAZYFLIE_3D;
const semArrasto: ParametrosQuad = { ...p, arrasto: ZERO };
const INTEGRADORES: NomeIntegrador[] = ['euler-semi-implicito', 'rk4'];

function simular(
  s0: EstadoQuad,
  u: EntradaQuad,
  par: ParametrosQuad,
  integrador: NomeIntegrador,
  duracao: number,
  dt = 0.002,
): EstadoQuad {
  let s = s0;
  const n = Math.round(duracao / dt);
  for (let i = 0; i < n; i++) s = passoQuad(integrador, s, u, par, dt);
  return s;
}

describe('forças e torques do Quad X', () => {
  const fh = (p.massa * G) / 4;
  const com = (delta: Quatro) => empuxoETorque(delta.map((d) => fh + d) as Quatro, p);

  it('hover: empuxo total = m·g e torque zero', () => {
    const { T, tau_B } = com([0, 0, 0, 0]);
    expect(T).toBeCloseTo(p.massa * G, 12);
    expect(norma(tau_B)).toBeLessThan(1e-15);
  });

  it('mais empuxo na frente (M1, M3) levanta o nariz: τy < 0', () => {
    const { tau_B } = com([0.01, 0, 0.01, 0]);
    expect(tau_B.y).toBeLessThan(0);
    expect(Math.abs(tau_B.x)).toBeLessThan(1e-15);
  });

  it('mais empuxo à esquerda (M2, M3) rola para a direita: τx > 0', () => {
    const { tau_B } = com([0, 0.01, 0.01, 0]);
    expect(tau_B.x).toBeGreaterThan(0);
    expect(Math.abs(tau_B.y)).toBeLessThan(1e-15);
  });

  it('hélices CCW (M1, M2) mais rápidas giram o corpo no sentido horário: τz < 0', () => {
    const { tau_B } = com([0.01, 0.01, 0, 0]);
    expect(tau_B.z).toBeLessThan(0);
    expect(Math.abs(tau_B.x) + Math.abs(tau_B.y)).toBeLessThan(1e-15);
  });

  it('empuxo máximo de cada motor é 0,148 N (o mesmo da Fase 1)', () => {
    expect(empuxoMaxMotor(p)).toBeCloseTo(0.148, 10);
  });
});

describe.each(INTEGRADORES)('validação física (%s)', (integrador) => {
  it('hover: com empuxo = m·g o drone não sai do lugar em 10 s', () => {
    const w = omegaParaEmpuxo((p.massa * G) / 4, p);
    const s = simular(estadoHover(vec3(1, 2, 3), p), { omegaCmd: [w, w, w, w] }, p, integrador, 10);
    expect(norma(sub(s.pos_W, vec3(1, 2, 3)))).toBeLessThan(1e-9);
    expect(norma(s.omega_B)).toBeLessThan(1e-12);
  });

  it('queda livre sem motores: aceleração = −g', () => {
    const s0 = estadoInicialQuad(vec3(0, 0, 100));
    const s = simular(s0, { omegaCmd: [0, 0, 0, 0] }, semArrasto, integrador, 2);
    expect(s.vel_W.z).toBeCloseTo(-2 * G, 9);
    // Euler semi-implícito erra a posição em O(dt): 0,5·g·t·dt ≈ 0,02 m
    const tol = integrador === 'rk4' ? 1e-9 : 0.03;
    expect(Math.abs(s.pos_W.z - (100 - 0.5 * G * 4))).toBeLessThan(tol);
  });

  it('com arrasto, a queda chega à velocidade terminal m·g/c_z', () => {
    const s = simular(
      estadoInicialQuad(vec3(0, 0, 1e4)),
      { omegaCmd: [0, 0, 0, 0] },
      p,
      integrador,
      20,
    );
    expect(s.vel_W.z).toBeCloseTo((-p.massa * G) / p.arrasto.z, 3);
  });

  it('rotação livre: momento angular e energia conservados, quatérnio unitário', () => {
    const s0: EstadoQuad = {
      ...estadoInicialQuad(vec3(0, 0, 100), exp(vec3(0.3, -0.2, 1))),
      omega_B: vec3(3, -5, 8),
    };
    const L0 = momentoAngular_W(s0, p);
    const E0 = energiaRotacao(s0, p);
    const s = simular(s0, { omegaCmd: [0, 0, 0, 0] }, semArrasto, integrador, 5);
    const erroL = norma(sub(momentoAngular_W(s, p), L0)) / norma(L0);
    const erroE = Math.abs(energiaRotacao(s, p) - E0) / E0;
    // O Euler semi-implícito é 1ª ordem e, para corpo rígido girando rápido,
    // não conserva a energia exatamente: deriva ~5% em 5 s com ω ≈ 10 rad/s.
    const tol = integrador === 'rk4' ? 1e-9 : 0.1;
    expect(erroL).toBeLessThan(tol);
    expect(erroE).toBeLessThan(tol);
    expect(Math.abs(normaQ(s.q_WB) - 1)).toBeLessThan(1e-12);
  });
});

describe('solução analítica e referência externa', () => {
  it('corpo simétrico (Ixx = Iyy) precessa com Ω = (Izz − Ixx)/Ixx · ωz', () => {
    const I = 1.4e-5;
    const I3 = 2.2e-5;
    const sim: ParametrosQuad = { ...semArrasto, inercia: vec3(I, I, I3) };
    const [w0, wz, t] = [2, 10, 1.7];
    const s0: EstadoQuad = { ...estadoInicialQuad(vec3(0, 0, 100)), omega_B: vec3(w0, 0, wz) };
    const s = simular(s0, { omegaCmd: [0, 0, 0, 0] }, sim, 'rk4', t, 0.001);
    const lambda = ((I3 - I) / I) * wz;
    expect(s.omega_B.x).toBeCloseTo(w0 * Math.cos(lambda * t), 8);
    expect(s.omega_B.y).toBeCloseTo(w0 * Math.sin(lambda * t), 8);
    expect(s.omega_B.z).toBeCloseTo(wz, 12);
  });

  it('motor: atraso de 1ª ordem chega a 63,2% em τ_m', () => {
    const W = 5000;
    const s = simular(
      estadoInicialQuad(),
      { omegaCmd: [W, W, W, W] },
      p,
      'rk4',
      p.tauMotor,
      0.0005,
    );
    expect(s.motores[0] / W).toBeCloseTo(1 - Math.exp(-1), 6);
  });

  it('motor: comando acima de Ω_max é saturado', () => {
    const d = derivadaQuad(estadoInicialQuad(), { omegaCmd: [1e6, -5, 0, 0] }, p);
    expect(d.motores[0]).toBeCloseTo(p.omegaMax / p.tauMotor, 6);
    expect(d.motores[1]).toBe(0);
  });

  // tests/fixtures/referencia_quad.json vem de tools/referencia_quad.py (SciPy,
  // DOP853 com tolerância 1e-11), escrito de forma independente.
  describe.each(referencia.casos)('igual ao SciPy: $nome', (caso) => {
    const s0 = deVetorQuad(caso.x0);
    const u: EntradaQuad = {
      omegaCmd: caso.omegaCmd as Quatro,
      vento_W: vec3(caso.vento[0] ?? 0, caso.vento[1] ?? 0, caso.vento[2] ?? 0),
    };
    const duracao = caso.t[caso.t.length - 1] ?? 0;
    const final = deVetorQuad(caso.x[caso.x.length - 1] ?? []);

    it('RK4 com dt = 2 ms concorda em posição, atitude e motores', () => {
      const s = simular(s0, u, p, 'rk4', duracao);
      expect(norma(sub(s.pos_W, final.pos_W))).toBeLessThan(1e-6);
      expect(norma(sub(s.omega_B, final.omega_B))).toBeLessThan(1e-6);
      const qf = final.q_WB;
      const dq = Math.abs(s.q_WB.w * qf.w + s.q_WB.x * qf.x + s.q_WB.y * qf.y + s.q_WB.z * qf.z);
      expect(1 - dq).toBeLessThan(1e-10);
      for (let i = 0; i < 4; i++) {
        expect(Math.abs((s.motores[i] ?? 0) - (final.motores[i] ?? 0))).toBeLessThan(1e-4);
      }
    });

    it('convergência: RK4 de 4ª ordem, Euler semi-implícito de 1ª', () => {
      const erro = (nome: NomeIntegrador, dt: number) =>
        norma(sub(simular(s0, u, p, nome, duracao, dt).pos_W, final.pos_W));
      const razaoRK4 = erro('rk4', 0.01) / erro('rk4', 0.005);
      const razaoEuler = erro('euler-semi-implicito', 0.002) / erro('euler-semi-implicito', 0.001);
      expect(razaoRK4).toBeGreaterThan(12);
      expect(razaoRK4).toBeLessThan(20);
      expect(razaoEuler).toBeGreaterThan(1.7);
      expect(razaoEuler).toBeLessThan(2.3);
    });
  });
});

describe('chão 3D', () => {
  it('para o drone, nivela e mantém a guinada', () => {
    const q = quat(Math.cos(0.5), 0.1, 0.1, Math.sin(0.5));
    const s: EstadoQuad = {
      ...estadoInicialQuad(vec3(1, 2, -0.01), q),
      vel_W: vec3(1, 1, -2),
      omega_B: vec3(1, 1, 1),
    };
    const { estado, noChao } = aplicarChao3D(s);
    expect(noChao).toBe(true);
    expect(estado.pos_W).toEqual(vec3(1, 2, 0));
    expect(norma(estado.vel_W)).toBe(0);
    expect(girar(estado.q_WB, EZ).z).toBeCloseTo(1, 12);
  });

  it('no ar não faz nada', () => {
    const s = estadoInicialQuad(vec3(0, 0, 1), IDENTIDADE);
    expect(aplicarChao3D(s).estado).toBe(s);
  });
});
