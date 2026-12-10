import { describe, expect, it } from 'vitest';
import { distancia } from '../../src/core/vec3';
import { EpisodioDirecao } from '../../src/sim/episodioDirecao';
import { CENARIOS_DIRECAO, cenarioBecoEmU, cenarioLabirinto } from '../../src/world/cenario';

describe('Fase extra: chegar só com a direção do destino', () => {
  it('mesma seed = mesmo episódio (determinismo)', () => {
    const rodar = () => {
      const ep = new EpisodioDirecao(cenarioLabirinto(), { seed: 3 });
      ep.rodar();
      return [ep.resultado, ep.tempo, ep.trocasDeMeta, ep.sim.estado.pos_W];
    };
    expect(rodar()).toEqual(rodar());
  });

  it('o planejador nunca recebe a chegada verdadeira antes de ver o marcador', () => {
    const c = cenarioBecoEmU();
    const ep = new EpisodioDirecao(c, { seed: 1 });
    const chegada = c.mundo.centro(c.chegada);
    while (!ep.terminou && ep.fase === 'explorando') {
      // a meta virtual pode até cair perto do destino, mas não é ele
      const meta = ep.navegador!.chegada;
      expect(meta.i === c.chegada.i && meta.j === c.chegada.j && meta.k === c.chegada.k).toBe(
        false,
      );
      ep.avancar(50);
    }
    expect(ep.fase).toBe('final');
    expect(distancia(ep.sim.estado.pos_W, chegada)).toBeLessThanOrEqual(6.01);
  });

  // "Pronto quando: o drone chega em todos os cenários sem bater, com só a
  // direção do destino, e o Bug mostra onde a falta de mapa atrapalha."
  for (const nome of Object.keys(CENARIOS_DIRECAO)) {
    it(`${nome}: mapa + meta virtual chega sem bater`, () => {
      for (const seed of [1, 2]) {
        const ep = new EpisodioDirecao(CENARIOS_DIRECAO[nome]!(), { seed });
        expect(ep.rodar(), `seed ${seed}`).toBe('chegou');
        expect(ep.tempo).toBeLessThan(40);
      }
    }, 60000);
  }

  it('com 5° de ruído na bússola ainda chega', () => {
    const ep = new EpisodioDirecao(cenarioLabirinto(), {
      seed: 4,
      bussola: { ruidoGraus: 5, alcanceMarcador: 6 },
    });
    expect(ep.rodar()).toBe('chegou');
  }, 60000);

  it('Bug: chega onde contornar basta e anda em círculo no beco em U', () => {
    const parede = new EpisodioDirecao(CENARIOS_DIRECAO['Parede com passagem']!(), {
      algoritmo: 'bug',
    });
    expect(parede.rodar()).toBe('chegou');
    const beco = new EpisodioDirecao(cenarioBecoEmU(), { algoritmo: 'bug', tempoMax: 60 });
    expect(beco.rodar()).toBe('tempo-esgotado');
    expect(beco.distanciaVoada).toBeGreaterThan(30); // voou, não ficou parado
  }, 60000);
});
