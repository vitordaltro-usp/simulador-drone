import { describe, expect, it } from 'vitest';
import { distancia } from '../../src/core/vec3';
import { iniciarVoo } from '../../src/sim/navegacao';
import { Simulador3D } from '../../src/sim/simulador3d';
import { CENARIOS_PRONTOS, cenarioParede } from '../../src/world/cenario';

/** Voa até a missão terminar ou estourar o tempo; devolve a folga mínima observada. */
function voar(sim: Simulador3D, tMax: number): void {
  while (sim.tempo < tMax && !sim.colisao && !sim.missao?.terminou) sim.avancar(50);
}

describe('navegação autônoma (Fase 3)', () => {
  // "Pronto quando: você desenha um labirinto, clica em voar e o drone chega sozinho sem bater."
  for (const [nome, criar] of Object.entries(CENARIOS_PRONTOS)) {
    it(`${nome}: chega à chegada sem bater`, () => {
      const c = criar();
      const sim = new Simulador3D();
      const plano = iniciarVoo(sim, c);
      expect(plano.motivo).toBe('ok');
      voar(sim, 120);
      expect(sim.colisao).toBeNull();
      expect(sim.missao?.terminou).toBe(true);
      expect(distancia(sim.estado.pos_W, c.mundo.centro(c.chegada))).toBeLessThan(0.1);
    });
  }

  it('detecta a colisão e congela o drone se mandarmos atravessar a parede', () => {
    const c = cenarioParede();
    const sim = new Simulador3D();
    iniciarVoo(sim, c);
    // ignora o plano e manda ir reto para a chegada
    sim.definirMissao(null);
    sim.alvo = { pos_W: c.mundo.centro(c.chegada), psi: 0 };
    voar(sim, 20);
    expect(sim.colisao).not.toBeNull();
    expect(sim.modo).toBe('desarmado');
    const p = sim.estado.pos_W;
    sim.avancar(100);
    expect(sim.estado.pos_W).toEqual(p);
  });

  it('plano impossível não cria missão', () => {
    const c = cenarioParede();
    c.mundo.definir(9, 2, 1, true);
    for (let k = 0; k < 6; k++)
      for (const j of [2, 3]) for (const i of [9, 10]) c.mundo.definir(i, j, k, true);
    const sim = new Simulador3D();
    expect(iniciarVoo(sim, c).motivo).toBe('sem-caminho');
    expect(sim.missao).toBeNull();
  });
});
