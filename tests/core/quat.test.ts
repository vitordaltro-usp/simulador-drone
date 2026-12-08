import { describe, expect, it } from 'vitest';
import {
  anguloEntre,
  conj,
  deColunas,
  deEixoAngulo,
  deEuler,
  derivadaQ,
  exp,
  girar,
  IDENTIDADE,
  log,
  mul,
  normaQ,
  paraEuler,
  quat,
  type Quat,
} from '../../src/core/quat';
import { cross, dot, EX, EY, EZ, norma, vec3, type Vec3 } from '../../src/core/vec3';

const pertoV = (a: Vec3, b: Vec3, tol = 1e-12) => {
  expect(a.x).toBeCloseTo(b.x, -Math.log10(tol));
  expect(a.y).toBeCloseTo(b.y, -Math.log10(tol));
  expect(a.z).toBeCloseTo(b.z, -Math.log10(tol));
};
const mesmaRotacao = (p: Quat, q: Quat) => expect(anguloEntre(p, q)).toBeLessThan(1e-7);

describe('vetores', () => {
  it('x × y = z (mão direita)', () => {
    pertoV(cross(EX, EY), EZ);
    pertoV(cross(EY, EZ), EX);
  });
  it('produto escalar e norma', () => {
    expect(dot(vec3(1, 2, 3), vec3(4, -5, 6))).toBe(12);
    expect(norma(vec3(3, 4, 12))).toBe(13);
  });
});

describe('quatérnios (Hamilton, w x y z)', () => {
  it('i·j = k, j·i = −k e i² = −1', () => {
    const i = quat(0, 1, 0, 0);
    const j = quat(0, 0, 1, 0);
    expect(mul(i, j)).toEqual(quat(0, 0, 0, 1));
    expect(mul(j, i).z).toBe(-1);
    expect(mul(i, i).w).toBe(-1);
  });

  it('90° em torno de +z leva x em y (regra da mão direita)', () => {
    pertoV(girar(deEixoAngulo(EZ, Math.PI / 2), EX), EY);
  });

  it('90° em torno de +x leva y em z, 90° em torno de +y leva z em x', () => {
    pertoV(girar(deEixoAngulo(EX, Math.PI / 2), EY), EZ);
    pertoV(girar(deEixoAngulo(EY, Math.PI / 2), EZ), EX);
  });

  it('girar é igual a q ⊗ (0, v) ⊗ q*', () => {
    const q = exp(vec3(0.3, -1.1, 0.7));
    const v = vec3(0.2, 1.5, -0.4);
    const r = mul(mul(q, quat(0, v.x, v.y, v.z)), conj(q));
    pertoV(girar(q, v), vec3(r.x, r.y, r.z));
  });

  it('p ⊗ q aplica q primeiro', () => {
    const p = deEixoAngulo(EZ, Math.PI / 2);
    const q = deEixoAngulo(EX, Math.PI / 2);
    // q leva y → z; depois p (em torno de z) deixa z parado
    pertoV(girar(mul(p, q), EY), EZ);
  });

  it('conjugado desfaz a rotação', () => {
    const q = exp(vec3(1, 2, -0.5));
    mesmaRotacao(mul(q, conj(q)), IDENTIDADE);
  });

  it('exp e log são inversos (ângulo até π)', () => {
    for (const th of [vec3(0.1, 0, 0), vec3(1, -2, 0.5), vec3(0, 0, 3), vec3(1e-10, 0, 0)]) {
      pertoV(log(exp(th)), th, 1e-9);
    }
  });

  it('log escolhe o caminho curto (q e −q dão o mesmo vetor)', () => {
    const q = exp(vec3(0.4, 0.2, -0.1));
    pertoV(log(quat(-q.w, -q.x, -q.y, -q.z)), log(q));
  });

  it('Euler Z-Y-X: ida e volta', () => {
    const e = { phi: 0.3, theta: -0.5, psi: 2.4 };
    const r = paraEuler(deEuler(e));
    expect(r.phi).toBeCloseTo(e.phi, 12);
    expect(r.theta).toBeCloseTo(e.theta, 12);
    expect(r.psi).toBeCloseTo(e.psi, 12);
  });

  it('Euler: q = qz(ψ) ⊗ qy(θ) ⊗ qx(φ)', () => {
    const e = { phi: 0.3, theta: -0.5, psi: 2.4 };
    const composto = mul(
      mul(deEixoAngulo(EZ, e.psi), deEixoAngulo(EY, e.theta)),
      deEixoAngulo(EX, e.phi),
    );
    mesmaRotacao(deEuler(e), composto);
  });

  it('em FLU, arfagem positiva abaixa o nariz e guinada positiva vira à esquerda', () => {
    expect(girar(deEuler({ phi: 0, theta: 0.2, psi: 0 }), EX).z).toBeLessThan(0);
    expect(girar(deEuler({ phi: 0, theta: 0, psi: 0.2 }), EX).y).toBeGreaterThan(0);
  });

  it('matriz de colunas → quatérnio recupera a rotação (todos os ramos de Shepperd)', () => {
    for (const th of [vec3(0.2, 0.1, 0), vec3(3, 0.1, 0), vec3(0, 3, 0.1), vec3(0.1, 0, 3)]) {
      const q = exp(th);
      mesmaRotacao(deColunas(girar(q, EX), girar(q, EY), girar(q, EZ)), q);
    }
  });

  it('derivada: ω constante no corpo integra para exp(ω·t)', () => {
    const w = vec3(0.5, -0.3, 1.2);
    let q: Quat = IDENTIDADE;
    const dt = 1e-4;
    for (let i = 0; i < 10000; i++) {
      const d = derivadaQ(q, w);
      q = quat(q.w + d.w * dt, q.x + d.x * dt, q.y + d.y * dt, q.z + d.z * dt);
    }
    expect(anguloEntre(q, exp(w))).toBeLessThan(1e-3);
    expect(normaQ(q)).toBeCloseTo(1, 3);
  });
});
