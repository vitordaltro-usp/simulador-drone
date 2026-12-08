import { describe, expect, it } from 'vitest';
import { distancia } from '../../src/core/vec3';
import { EpisodioDinamico } from '../../src/sim/episodioDinamico';
import { DIFICULDADES, type Dificuldade } from '../../src/world/agentes';
import { cenarioFloresta, cenarioLabirinto, cenarioVazio } from '../../src/world/cenario';

const NENHUM: Dificuldade = { ...DIFICULDADES.facil, passaros: 0, pessoas: 0 };

describe('Fase 5: voo com obstáculos dinâmicos', () => {
  it('mesma seed = mesmo episódio (determinismo)', () => {
    const rodar = () => {
      const ep = new EpisodioDinamico(cenarioLabirinto(), { seed: 3 });
      ep.rodar();
      return [ep.resultado, ep.tempo, ep.navegador.replanejamentos, ep.sim.estado.pos_W];
    };
    expect(rodar()).toEqual(rodar());
  });

  // "Pronto quando: em cenários com obstáculos aleatórios, o drone chega ao
  // destino na grande maioria das execuções." Aqui, uma amostra pequena (o
  // benchmark completo fica na página e em docs/fase5-dinamicos.md).
  for (const [nome, criar] of [
    ['Labirinto', cenarioLabirinto],
    ['Floresta', () => cenarioFloresta()],
  ] as const) {
    it(`${nome}, nível difícil, seeds 1 a 6: chega sem bater`, () => {
      for (let seed = 1; seed <= 6; seed++) {
        const c = criar();
        const ep = new EpisodioDinamico(c, { dificuldade: DIFICULDADES.dificil, seed });
        expect(ep.rodar(), `seed ${seed}`).toBe('chegou');
        expect(distancia(ep.sim.estado.pos_W, c.mundo.centro(c.chegada))).toBeLessThan(0.15);
      }
    });
  }

  it('sem obstáculos, voa como na Fase 4 (sem replanejar)', () => {
    const ep = new EpisodioDinamico(cenarioLabirinto(), { dificuldade: NENHUM });
    expect(ep.rodar()).toBe('chegou');
    expect(ep.navegador.replanejamentos).toBe(0);
    expect(ep.navegador.ciclosReativos).toBe(0);
  });

  it('surpresa: um pássaro mirando o caminho do drone é detectado e evitado', () => {
    for (let seed = 1; seed <= 5; seed++) {
      const ep = new EpisodioDinamico(cenarioVazio(), { dificuldade: NENHUM, seed });
      ep.avancar(500 * 2); // 2 s: já voando
      const a = ep.surpresa();
      expect(a, `seed ${seed}`).not.toBeNull();
      expect(ep.rodar(), `seed ${seed}`).toBe('chegou');
      // reagiu (replanejou ou desviou) e não chegou a encostar
      expect(ep.navegador.replanejamentos + ep.navegador.ciclosReativos).toBeGreaterThan(0);
      expect(ep.folgaMinima).toBeGreaterThan(0.07);
    }
  });

  it('sem desvio nenhum, a mesma surpresa bate (o teste acima não é sorte)', () => {
    let batidas = 0;
    for (let seed = 1; seed <= 5; seed++) {
      const ep = new EpisodioDinamico(cenarioVazio(), {
        dificuldade: NENHUM,
        seed,
        // sem camada reativa e sem replanejar (conflito só "visto" com 0,1 ms de antecedência)
        navegador: { reativo: false, intervaloPeriodico: 0, horizonteConflito: 1e-4 },
      });
      ep.avancar(500 * 2);
      ep.surpresa();
      if (ep.rodar() === 'bateu-agente') batidas++;
    }
    expect(batidas).toBeGreaterThanOrEqual(3);
  });
});
