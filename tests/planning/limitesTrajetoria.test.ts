import { describe, expect, it } from 'vitest';
import { distancia, vec3 } from '../../src/core/vec3';
import {
  dentroDosLimites,
  empuxoNecessario,
  escalarTempo,
  LIMITES_TRAJETORIA_PADRAO,
  picos,
  trajetoriaNosLimites,
  type LimitesTrajetoria,
} from '../../src/planning/limitesTrajetoria';
import { gerarTrajetoria } from '../../src/planning/trajetoria';

const RAD = Math.PI / 180;
const W = [vec3(0, 0, 1), vec3(3, 0, 1), vec3(3, 3, 2), vec3(-1, 4, 1), vec3(-1, 0, 0.5)];

describe('empuxoNecessario', () => {
  it('pairando: vertical, g', () => {
    const e = empuxoNecessario(vec3(0, 0, 0));
    expect(e.inclinacao).toBe(0);
    expect(e.empuxoPorMassa).toBeCloseTo(9.81, 12);
  });
  it('acelerando g para o lado: 45° e g·√2', () => {
    const e = empuxoNecessario(vec3(9.81, 0, 0));
    expect(e.inclinacao).toBeCloseTo(45 * RAD, 12);
    expect(e.empuxoPorMassa).toBeCloseTo(9.81 * Math.SQRT2, 12);
  });
});

describe('escalarTempo', () => {
  it('mesmo caminho; velocidade ÷ k e aceleração ÷ k²', () => {
    const a = gerarTrajetoria(W, [1, 1.5, 2, 1]);
    const b = escalarTempo(a, 2);
    expect(b.duracao).toBeCloseTo(2 * a.duracao, 12);
    const pa = picos(a, 0.001);
    const pb = picos(b, 0.002);
    expect(pb.vel).toBeCloseTo(pa.vel / 2, 6);
    expect(pb.acel).toBeCloseTo(pa.acel / 4, 6);
    expect(b.derivada(3, 0)).toEqual(a.derivada(1.5, 0));
  });
});

describe('trajetoriaNosLimites', () => {
  const casos: [string, LimitesTrajetoria][] = [
    ['padrão', LIMITES_TRAJETORIA_PADRAO],
    ['devagar', { ...LIMITES_TRAJETORIA_PADRAO, vMax: 0.5, aMax: 1 }],
    // aceleração alta, mas a inclinação de 20° é quem manda: tan(20°)·g ≈ 3,6 m/s²
    ['pouca inclinação', { ...LIMITES_TRAJETORIA_PADRAO, aMax: 10, inclinacaoMax: 20 * RAD }],
    ['pouco empuxo', { ...LIMITES_TRAJETORIA_PADRAO, aMax: 10, empuxoMaxPorMassa: 11 }],
  ];
  for (const [nome, lim] of casos) {
    it(`${nome}: respeita todos os limites e encosta em algum`, () => {
      const tr = trajetoriaNosLimites(W, lim);
      const p = picos(tr, 0.002);
      expect(dentroDosLimites(p, lim, 0.01)).toBe(true);
      // "encosta": pelo menos um limite usado a ≥ 90%
      const uso = Math.max(
        p.vel / lim.vMax,
        p.acel / lim.aMax,
        p.inclinacao / lim.inclinacaoMax,
        p.empuxoPorMassa / lim.empuxoMaxPorMassa,
      );
      expect(uso).toBeGreaterThan(0.9);
      // continua passando pelos waypoints
      expect(tr.derivada(tr.duracao, 0)).toEqual(
        expect.objectContaining({ x: expect.closeTo(-1, 9) }),
      );
    });
  }

  it('mais folga nos limites → trajetória mais rápida', () => {
    const lenta = trajetoriaNosLimites(W, { ...LIMITES_TRAJETORIA_PADRAO, vMax: 1, aMax: 2 });
    const rapida = trajetoriaNosLimites(W, LIMITES_TRAJETORIA_PADRAO);
    expect(rapida.duracao).toBeLessThan(lenta.duracao);
  });
});

describe('alocação de tempo com largada em movimento (Fase 5)', () => {
  it('respeita os limites e mantém a velocidade inicial', () => {
    const pts = [vec3(0, 0, 1), vec3(3, 0, 1), vec3(3, 3, 1.5), vec3(0, 4, 1)];
    const inicio = { vel_W: vec3(0, 2.5, 0), acel_W: vec3(1, 0, 0), jerk_W: vec3(0, 0, 0) };
    const l = LIMITES_TRAJETORIA_PADRAO;
    const tr = trajetoriaNosLimites(pts, l, { inicio });
    expect(distancia(tr.derivada(0, 1), inicio.vel_W)).toBeLessThan(1e-9);
    expect(dentroDosLimites(picos(tr, 0.005), l, 0.03)).toBe(true);
  });
});
