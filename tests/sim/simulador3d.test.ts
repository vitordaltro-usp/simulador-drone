import { describe, expect, it } from 'vitest';
import { girar, paraEuler } from '../../src/core/quat';
import { distancia, EZ, norma, vec3 } from '../../src/core/vec3';
import { estadoHover } from '../../src/physics/quadricoptero';
import { missaoQuadrado, Simulador3D } from '../../src/sim/simulador3d';

const RAD = Math.PI / 180;

function noAr(): Simulador3D {
  const sim = new Simulador3D();
  sim.reiniciar(estadoHover(vec3(0, 0, 1), sim.config.parametros));
  sim.alvo = { pos_W: vec3(0, 0, 1), psi: 0 };
  return sim;
}

describe('voo autônomo (modo posição)', () => {
  it('decola do chão e faz hover a 1 m sem sobressinal relevante', () => {
    const sim = new Simulador3D();
    sim.alvo = { pos_W: vec3(0, 0, 1), psi: 0 };
    let zMax = 0;
    for (let i = 0; i < 500 * 6; i++) {
      sim.passo();
      zMax = Math.max(zMax, sim.estado.pos_W.z);
    }
    expect(Math.abs(sim.estado.pos_W.z - 1)).toBeLessThan(0.01);
    expect(zMax).toBeLessThan(1.05);
    expect(norma(sim.estado.vel_W)).toBeLessThan(0.01);
  });

  it('degrau de 1 m em x: acomoda (±5 cm) em menos de 3 s, sobressinal < 5%', () => {
    const sim = noAr();
    sim.alvo = { pos_W: vec3(1, 0, 1), psi: 0 };
    let xMax = 0;
    let acomodou = -1;
    for (let i = 0; i < 500 * 5; i++) {
      sim.passo();
      const x = sim.estado.pos_W.x;
      xMax = Math.max(xMax, x);
      if (Math.abs(x - 1) > 0.05) acomodou = -1;
      else if (acomodou < 0) acomodou = sim.tempo;
    }
    expect(acomodou).toBeGreaterThan(0);
    expect(acomodou).toBeLessThan(3);
    expect(xMax).toBeLessThan(1.05);
    expect(Math.abs(sim.estado.pos_W.z - 1)).toBeLessThan(0.01);
  });

  it('respeita a inclinação máxima num deslocamento grande', () => {
    const sim = noAr();
    sim.alvo = { pos_W: vec3(10, 10, 1), psi: 0 };
    let inclMax = 0;
    for (let i = 0; i < 500 * 4; i++) {
      sim.passo();
      const e = paraEuler(sim.estado.q_WB);
      inclMax = Math.max(inclMax, Math.acos(Math.cos(e.phi) * Math.cos(e.theta)));
    }
    expect(inclMax).toBeLessThan(sim.controle.limites.inclinacaoMax + 2 * RAD);
  });

  it('gira 90° em guinada sem sair do lugar', () => {
    const sim = noAr();
    sim.alvo = { pos_W: vec3(0, 0, 1), psi: Math.PI / 2 };
    sim.avancar(500 * 4);
    expect(paraEuler(sim.estado.q_WB).psi).toBeCloseTo(Math.PI / 2, 2);
    expect(distancia(sim.estado.pos_W, vec3(0, 0, 1))).toBeLessThan(0.02);
  });

  it('com 20% de carga extra, o integrador leva o drone de volta ao alvo', () => {
    const sim = new Simulador3D();
    sim.config.parametros.massa *= 1.2;
    sim.alvo = { pos_W: vec3(0, 0, 1), psi: 0 };
    sim.avancar(500 * 12);
    expect(Math.abs(sim.estado.pos_W.z - 1)).toBeLessThan(0.01);
  });

  it('com vento de 2 m/s, segura a posição', () => {
    const sim = noAr();
    sim.vento_W = vec3(2, -1, 0);
    sim.avancar(500 * 15);
    expect(distancia(sim.estado.pos_W, vec3(0, 0, 1))).toBeLessThan(0.02);
  });

  it('voa a missão do quadrado e termina', () => {
    const sim = new Simulador3D();
    sim.definirMissao(missaoQuadrado());
    sim.missao!.repetir = false;
    for (let i = 0; i < 500 * 40 && !sim.missao!.terminou; i++) sim.passo();
    expect(sim.missao!.terminou).toBe(true);
    expect(distancia(sim.estado.pos_W, vec3(-1, -1, 1))).toBeLessThan(0.1);
  });

  it('recupera de um empurrão lateral', () => {
    const sim = noAr();
    sim.empurrar(vec3(0, sim.config.parametros.massa * 9.81, 0), 0.15);
    sim.avancar(500 * 8);
    expect(distancia(sim.estado.pos_W, vec3(0, 0, 1))).toBeLessThan(0.02);
  });

  it('é determinístico: duas execuções iguais dão o mesmo estado', () => {
    const a = noAr();
    const b = noAr();
    for (const s of [a, b]) {
      s.alvo = { pos_W: vec3(1, -2, 2), psi: 1 };
      s.avancar(1234);
    }
    expect(a.estado).toEqual(b.estado);
  });
});

describe('modos manuais', () => {
  it('ângulo: manche neutro mantém o hover nivelado', () => {
    const sim = noAr();
    sim.mudarModo('angulo');
    sim.avancar(500 * 3);
    expect(Math.abs(sim.estado.pos_W.z - 1)).toBeLessThan(0.05);
    expect(norma(sim.estado.omega_B)).toBeLessThan(1e-3);
  });

  it('ângulo: arfagem para frente leva o drone para +x do corpo', () => {
    const sim = noAr();
    sim.mudarModo('angulo');
    sim.manches.arfagem = 0.5;
    sim.avancar(500);
    expect(paraEuler(sim.estado.q_WB).theta).toBeCloseTo(15 * RAD, 2);
    expect(sim.estado.vel_W.x).toBeGreaterThan(0.5);
  });

  it('acro: segura a taxa pedida e dá uma volta completa (flip)', () => {
    const sim = new Simulador3D();
    sim.reiniciar(estadoHover(vec3(0, 0, 20), sim.config.parametros));
    sim.mudarModo('acro');
    sim.manches.rolagem = 1;
    sim.manches.acelerador = 0.3;
    const taxa = sim.config.manual.taxasAcro.x;
    // 360° na taxa máxima, mais o tempo de subida da taxa
    const passos = Math.round(((2 * Math.PI) / taxa) * 500) + 40;
    let maxP = 0;
    let zCorpoMin = 1;
    for (let i = 0; i < passos; i++) {
      sim.passo();
      maxP = Math.max(maxP, sim.estado.omega_B.x);
      zCorpoMin = Math.min(zCorpoMin, girar(sim.estado.q_WB, EZ).z);
    }
    // passou de cabeça para baixo
    expect(zCorpoMin).toBeLessThan(-0.99);
    expect(maxP).toBeGreaterThan(0.95 * taxa);
    expect(maxP).toBeLessThan(1.1 * taxa);
    sim.manches.rolagem = 0;
    sim.avancar(250);
    // soltou o manche: no acro o drone para de girar e fica na atitude em que está
    expect(norma(sim.estado.omega_B)).toBeLessThan(0.05);
  });

  it('desarmado: motores param e o drone cai', () => {
    const sim = noAr();
    sim.mudarModo('desarmado');
    sim.avancar(500);
    expect(sim.estado.pos_W.z).toBe(0);
    expect(sim.noChao).toBe(true);
  });
});
