import { describe, expect, it } from 'vitest';
import { distancia, norma, sub, vec3, ZERO } from '../../src/core/vec3';
import { preverPosicao, Rastreador } from '../../src/perception/rastreador';
import { SensorAlcance } from '../../src/perception/sensorAlcance';
import type { Agente } from '../../src/world/agentes';
import { cenarioParede } from '../../src/world/cenario';

const passaro = (id: number, x: number, y: number, z = 1): Agente => ({
  id,
  tipo: 'passaro',
  pos_W: vec3(x, y, z),
  vel_W: ZERO,
  destino_W: null,
  velPerna: 0,
  paradoAte: 0,
});

describe('sensor de alcance', () => {
  it('vê o que está no alcance e com linha de visada; não vê atrás da parede', () => {
    const c = cenarioParede(); // parede em x ∈ [−0,5; 0,5], passagem em y ∈ [−4; −3]
    const s = new SensorAlcance({ alcance: 5, ruido: 0, frequencia: 20 });
    const drone = vec3(-4, 4, 1);
    const ags = [
      passaro(1, -2, 2),
      passaro(2, 2, 4),
      passaro(3, -4, 4 - 5.2),
      passaro(4, -4, 4 - 5.1),
    ];
    const ids = s.ler(drone, ags, c.mundo, 0).map((d) => d.id);
    // 1: perto e livre · 2: atrás da parede · 3: longe (5,2 − 0,15 > 5) · 4: dentro (5,1 − 0,15)
    expect(ids).toEqual([1, 4]);
  });

  it('com ruído, a média das medidas fica perto da verdade', () => {
    const s = new SensorAlcance({ alcance: 10, ruido: 0.1, frequencia: 20 }, 3);
    const a = passaro(1, 1, 1, 1);
    let sx = 0;
    const N = 2000;
    for (let n = 0; n < N; n++) sx += s.ler(ZERO, [a], null, n)[0]!.pos_W.x;
    expect(sx / N).toBeCloseTo(1, 1);
  });
});

describe('rastreador α-β', () => {
  it('estima a velocidade de um objeto em linha reta e prevê onde ele vai estar', () => {
    const r = new Rastreador();
    const v = vec3(1, -0.5, 0.2);
    for (let n = 0; n <= 20; n++) {
      const t = n * 0.05;
      r.atualizar(
        [{ id: 7, tipo: 'passaro', pos_W: vec3(v.x * t, 2 + v.y * t, 1 + v.z * t), tempo: t }],
        t,
      );
    }
    const o = r.trilhas.get(7)!;
    expect(norma(sub(o.vel_W, v))).toBeLessThan(1e-9);
    // previsão 1 s à frente
    expect(distancia(preverPosicao(o, 2), vec3(2 * v.x, 2 + 2 * v.y, 1 + 2 * v.z))).toBeLessThan(
      1e-9,
    );
  });

  it('acompanha uma curva em poucas leituras', () => {
    const r = new Rastreador();
    let p = ZERO;
    let t = 0;
    const ler = (v: ReturnType<typeof vec3>, n: number) => {
      for (let k = 0; k < n; k++) {
        t += 0.05;
        p = vec3(p.x + v.x * 0.05, p.y + v.y * 0.05, 0);
        r.atualizar([{ id: 1, tipo: 'pessoa', pos_W: p, tempo: t }], t);
      }
    };
    ler(vec3(1, 0, 0), 20);
    ler(vec3(0, 1, 0), 8); // virou 90°
    const o = r.trilhas.get(1)!;
    expect(norma(sub(o.vel_W, vec3(0, 1, 0)))).toBeLessThan(0.15);
    expect(o.vel_W.z).toBe(0); // pessoa: sem velocidade vertical
  });

  it('esquece trilhas sem medida depois do tempo de memória', () => {
    const r = new Rastreador({ alfa: 0.7, beta: 0.4, tempoMemoria: 1 });
    r.atualizar([{ id: 1, tipo: 'passaro', pos_W: ZERO, tempo: 0 }], 0);
    r.atualizar([], 0.9);
    expect(r.trilhas.has(1)).toBe(true);
    r.atualizar([], 1.1);
    expect(r.trilhas.has(1)).toBe(false);
  });
});
