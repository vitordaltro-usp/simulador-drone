import { describe, expect, it } from 'vitest';
import { atitudeDeEmpuxo, erroAtitude } from '../../src/control/cascata3d';
import { deEuler, exp, girar, IDENTIDADE, log, paraEuler } from '../../src/core/quat';
import { EX, EY, EZ, norma, normalizar, sub, vec3 } from '../../src/core/vec3';

describe('peças da cascata 3D', () => {
  it('atitude de empuxo vertical é só a guinada', () => {
    const e = paraEuler(atitudeDeEmpuxo(EZ, 1.2));
    expect(e.phi).toBeCloseTo(0, 12);
    expect(e.theta).toBeCloseTo(0, 12);
    expect(e.psi).toBeCloseTo(1.2, 12);
  });

  it('atitude de empuxo: z do corpo aponta para o empuxo e x fica no rumo', () => {
    const b3 = normalizar(vec3(0.3, -0.2, 1));
    const q = atitudeDeEmpuxo(b3, 0.5);
    expect(norma(sub(girar(q, EZ), b3))).toBeLessThan(1e-12);
    // y do corpo é perpendicular ao rumo: x do corpo fica no plano (rumo, b3)
    const rumo = vec3(Math.cos(0.5), Math.sin(0.5), 0);
    const b2 = girar(q, EY);
    expect(b2.x * rumo.x + b2.y * rumo.y).toBeCloseTo(0, 12);
    expect(girar(q, EX).x).toBeGreaterThan(0);
  });

  it('para acelerar para +x, o nariz abaixa (θ > 0)', () => {
    const q = atitudeDeEmpuxo(normalizar(vec3(0.3, 0, 1)), 0);
    expect(paraEuler(q).theta).toBeGreaterThan(0);
  });

  it('erro de atitude ≈ ângulo · eixo para erros pequenos, no referencial do corpo', () => {
    const q = deEuler({ phi: 0, theta: 0, psi: Math.PI / 2 }); // drone virado para o norte
    const qRef = deEuler({ phi: 0.05, theta: 0, psi: Math.PI / 2 }); // pede rolagem
    const e = erroAtitude(q, qRef);
    expect(e.x).toBeCloseTo(0.05, 4);
    expect(Math.abs(e.y) + Math.abs(e.z)).toBeLessThan(1e-12);
  });

  it('erro de atitude escolhe o caminho curto', () => {
    const qRef = exp(vec3(0, 0, 3.0));
    const qRefNeg = { w: -qRef.w, x: -qRef.x, y: -qRef.y, z: -qRef.z };
    expect(erroAtitude(IDENTIDADE, qRefNeg).z).toBeCloseTo(erroAtitude(IDENTIDADE, qRef).z, 12);
    expect(erroAtitude(IDENTIDADE, qRef).z).toBeGreaterThan(0);
    expect(log(qRef).z).toBeCloseTo(3, 12);
  });
});
