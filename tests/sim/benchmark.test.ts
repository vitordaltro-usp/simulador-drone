import { describe, expect, it } from 'vitest';
import { vec3 } from '../../src/core/vec3';
import {
  folgaParede,
  medirEpisodio,
  RAIO_FOLGA,
  resumir,
  tarefasBenchmark,
  type MetricasEpisodio,
} from '../../src/sim/benchmark';
import { respostaDegrau, vooRobustez } from '../../src/sim/ensaios';
import { GradeVoxels } from '../../src/world/gradeVoxels';

describe('benchmark (Fase 7)', () => {
  it('folga até a parede: distância à face do voxel, limitada ao raio de busca', () => {
    const g = new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5);
    expect(folgaParede(g, vec3(0, 0, 1))).toBe(RAIO_FOLGA);
    const c = g.celulaDe(vec3(1.2, 0.2, 1.2));
    g.definir(c.i, c.j, c.k, true);
    const caixa = g.caixa(c);
    // ponto 0,3 m a oeste da face oeste do voxel, na mesma altura
    const p = vec3(
      caixa.min.x - 0.3,
      (caixa.min.y + caixa.max.y) / 2,
      (caixa.min.z + caixa.max.z) / 2,
    );
    expect(folgaParede(g, p)).toBeCloseTo(0.3, 9);
  });

  it('mapa conhecido (Fase 4) no labirinto: chega sem bater e mede tudo', () => {
    const m = medirEpisodio('conhecido', 'Labirinto', 1);
    expect(m.resultado).toBe('chegou');
    expect(m.colidiu).toBe(false);
    expect(m.comprimento).toBeGreaterThan(10);
    expect(m.folgaParede).toBeGreaterThan(0.07); // raio do drone
    expect(m.planejamentos).toBe(1);
  });

  it('obstáculos dinâmicos: determinístico com a mesma seed', () => {
    const a = medirEpisodio('dinamico', 'Janela no alto', 3);
    const b = medirEpisodio('dinamico', 'Janela no alto', 3);
    expect(a.resultado).toBe('chegou');
    expect(b.tempo).toBe(a.tempo);
    expect(b.comprimento).toBe(a.comprimento);
    expect(b.replanejamentos).toBe(a.replanejamentos);
    expect(a.folgaAgente).toBeGreaterThan(0.07);
  });

  it('resumir: médias só dos que chegaram, folga no pior caso', () => {
    const base: MetricasEpisodio = {
      suite: 'bug',
      cenario: 'X',
      seed: 1,
      resultado: 'chegou',
      chegou: true,
      tempo: 10,
      comprimento: 12,
      folgaParede: 0.3,
      folgaAgente: NaN,
      colidiu: false,
      replanejamentos: 0,
      planejamentos: 0,
      msPlanejamento: 0,
    };
    const r = resumir([
      base,
      { ...base, seed: 2, tempo: 20, folgaParede: 0.2 },
      {
        ...base,
        seed: 3,
        resultado: 'tempo-esgotado',
        chegou: false,
        tempo: 120,
        folgaParede: 0.25,
      },
    ]);
    expect(r.sucessos).toBe(2);
    expect(r.tempoMedio).toBe(15);
    expect(r.folgaParedeMin).toBe(0.2);
    expect(r.msPorPlanejamento).toBeNaN();
    expect(r.falhas).toEqual(['seed 3: tempo-esgotado']);
  });

  it('tarefas: a Fase 4 roda uma vez por cenário, as outras N', () => {
    const t = tarefasBenchmark(3, ['conhecido', 'direcao']);
    expect(t.filter((x) => x.suite === 'conhecido').every((x) => x.seeds.length === 1)).toBe(true);
    expect(t.filter((x) => x.suite === 'direcao').every((x) => x.seeds.length === 3)).toBe(true);
    expect(t.some((x) => x.cenario === 'Beco em U')).toBe(true);
  });
});

describe('ensaios de controle (seção 9)', () => {
  it('degrau de 1 m em x e z: pouco sobressinal, acomoda em menos de 3 s, erro de mm', () => {
    for (const eixo of ['x', 'z'] as const) {
      const d = respostaDegrau(eixo);
      expect(d.sobressinal).toBeLessThan(10);
      expect(d.tempoSubida).toBeGreaterThan(0.3);
      expect(d.tempoAcomodacao).toBeLessThan(3);
      expect(d.erroRegime).toBeLessThan(0.01);
    }
  });

  it('robustez: ±20% de massa com vento de 2 m/s ainda chega', () => {
    for (const m of [0.8, 1.2]) {
      const r = vooRobustez(m, 2);
      expect(r.resultado).toBe('chegou');
      expect(r.erroRms).toBeLessThan(0.15);
    }
  });

  it('robustez: com 40% a mais de massa o drone não fica preso na decolagem', () => {
    const r = vooRobustez(1.4, 0);
    expect(r.resultado).not.toBe('tempo-esgotado');
  });
});
