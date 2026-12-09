import { describe, expect, it } from 'vitest';
import { EpisodioExploracao } from '../../src/sim/episodioExploracao';
import { CENARIOS_PRONTOS, cenarioLabirinto } from '../../src/world/cenario';

describe('Fase 6: voo num mapa desconhecido com LIDAR', () => {
  it('mesma seed = mesmo episódio (determinismo)', () => {
    const rodar = () => {
      const ep = new EpisodioExploracao(cenarioLabirinto(), { seed: 3 });
      ep.rodar();
      return [ep.resultado, ep.tempo, ep.navegador.replanejamentos, ep.sim.estado.pos_W];
    };
    expect(rodar()).toEqual(rodar());
  });

  it('o drone começa sem saber nada do mapa', () => {
    const ep = new EpisodioExploracao(cenarioLabirinto(), { seed: 1 });
    // só o que a primeira varredura (parado na largada) viu
    const q = ep.qualidade();
    expect(q.superficiesDescobertas).toBeLessThan(q.superficies / 4);
  });

  // "Pronto quando: o drone atravessa um mapa que não conhecia e o mapa
  // construído se parece com o real."
  for (const nome of Object.keys(CENARIOS_PRONTOS)) {
    it(`${nome}: chega sem bater e o mapa bate com o mundo`, () => {
      for (const seed of [1, 2]) {
        const ep = new EpisodioExploracao(CENARIOS_PRONTOS[nome]!(), { seed });
        expect(ep.rodar(), `seed ${seed}`).toBe('chegou');
        const q = ep.qualidade();
        if (q.superficies === 0) continue; // cenário vazio
        expect(q.acertos / q.conhecidas).toBeGreaterThan(0.93);
        expect(q.superficiesVistasDescobertas / q.superficiesVistas).toBeGreaterThan(0.9);
        expect(q.falsosLivres).toBeLessThanOrEqual(5);
      }
    }, 60000);
  }
});
