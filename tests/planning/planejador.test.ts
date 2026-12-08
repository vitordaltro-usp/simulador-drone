import { describe, expect, it } from 'vitest';
import { criarRng } from '../../src/core/rng';
import { somaEscalada, sub, vec3, type Vec3 } from '../../src/core/vec3';
import { inflar } from '../../src/planning/inflacao';
import { segmentoLivre, simplificarCaminho } from '../../src/planning/linhaDeVisada';
import { planejar } from '../../src/planning/planejador';
import { CENARIOS_PRONTOS, cenarioJanela, cenarioParede } from '../../src/world/cenario';
import { distanciaPontoCaixa } from '../../src/world/geometria';
import { GradeVoxels, ind3 } from '../../src/world/gradeVoxels';

/** Menor distância (na métrica da caixa ≈ euclidiana) do segmento aos voxels ocupados, por amostragem. */
function folgaMinima(mapa: GradeVoxels, pontos: Vec3[]): number {
  let min = Infinity;
  const ocupadas = mapa.ocupadas().map((c) => mapa.caixa(c));
  for (let n = 1; n < pontos.length; n++) {
    const a = pontos[n - 1]!;
    const d = sub(pontos[n]!, a);
    for (let t = 0; t <= 1; t += 0.01) {
      const p = somaEscalada(a, d, t);
      for (const c of ocupadas) min = Math.min(min, distanciaPontoCaixa(p, c));
    }
  }
  return min;
}

describe('inflação', () => {
  it('margem 0 não muda nada (sem chão)', () => {
    const c = cenarioParede();
    expect(Array.from(inflar(c.mundo, 0, false).celulas)).toEqual(Array.from(c.mundo.celulas));
  });

  it('voxel de 0,25 m com margem 0,15 m bloqueia faces e arestas vizinhas, não os cantos', () => {
    const g = new GradeVoxels({ nx: 5, ny: 5, nz: 5 }, 0.25);
    g.definir(2, 2, 2, true);
    const inf = inflar(g, 0.15, false);
    // centro da vizinha de face está a 0,125 m da caixa; de aresta, 0,125 m em
    // cada eixo (dentro da caixa engordada); de canto também (0,125 < 0,15 nos 3 eixos)
    expect(inf.ocupado(3, 2, 2)).toBe(true);
    expect(inf.ocupado(3, 3, 2)).toBe(true);
    expect(inf.ocupado(3, 3, 3)).toBe(true);
    expect(inf.ocupado(4, 2, 2)).toBe(false); // 0,375 m de distância
    expect(inf.contarOcupadas()).toBe(27);
  });

  it('chão como obstáculo bloqueia as camadas abaixo da margem', () => {
    const g = new GradeVoxels({ nx: 2, ny: 2, nz: 4 }, 0.25);
    const inf = inflar(g, 0.15, true); // centros em z = 0,125 (bloqueia) e 0,375 (livre)
    expect(inf.ocupado(0, 0, 0)).toBe(true);
    expect(inf.ocupado(0, 0, 1)).toBe(false);
  });
});

describe('linha de visada e simplificação', () => {
  it('segmento atravessando uma parede não é livre; contornando é', () => {
    const c = cenarioParede();
    const m = c.mundo;
    const a = m.centro(ind3(3, 15, 1));
    const b = m.centro(ind3(16, 15, 1));
    expect(segmentoLivre(m, 0.15, a, b)).toBe(false);
    const meio = m.centro(ind3(9, 2, 1));
    expect(segmentoLivre(m, 0.15, meio, m.centro(ind3(10, 2, 1)))).toBe(true);
  });

  it('simplificação mantém as pontas e remove pontos colineares', () => {
    const pts = [0, 1, 2, 3, 4].map((x) => vec3(x, 0, 1));
    expect(simplificarCaminho(pts, () => true)).toEqual([pts[0], pts[4]]);
    expect(simplificarCaminho(pts, () => false)).toEqual(pts);
  });
});

describe('planejador', () => {
  it('todos os cenários prontos têm caminho com folga ≥ margem', () => {
    for (const [nome, criar] of Object.entries(CENARIOS_PRONTOS)) {
      const c = criar();
      const plano = planejar(c.mundo, c.largada, c.chegada, { margem: 0.15 });
      expect(plano.motivo, nome).toBe('ok');
      expect(plano.waypoints_W.length).toBeLessThanOrEqual(plano.caminhoBruto_W.length);
      expect(plano.comprimento).toBeLessThanOrEqual(plano.comprimentoBruto + 1e-9);
      expect(folgaMinima(c.mundo, plano.caminhoBruto_W), nome).toBeGreaterThanOrEqual(0.15 - 1e-9);
      expect(folgaMinima(c.mundo, plano.waypoints_W), nome).toBeGreaterThanOrEqual(0.15 - 1e-9);
    }
  });

  it('janela no alto: o caminho sobe até a janela', () => {
    const c = cenarioJanela();
    const plano = planejar(c.mundo, c.largada, c.chegada);
    expect(Math.max(...plano.celulas.map((x) => x.k))).toBeGreaterThanOrEqual(3);
  });

  it('folga garantida também em mapas aleatórios e com voxel de 0,25 m', () => {
    const rng = criarRng(5);
    let achou = 0;
    for (let t = 0; t < 10; t++) {
      const g = new GradeVoxels({ nx: 16, ny: 16, nz: 6 }, 0.25);
      for (let n = 0; n < g.total; n++) if (rng() < 0.12) g.celulas[n] = 1;
      const a = ind3(1, 1, 2);
      const b = ind3(14, 14, 3);
      for (const c of [a, b]) g.definir(c.i, c.j, c.k, false);
      const plano = planejar(g, a, b, { margem: 0.1 });
      if (plano.motivo !== 'ok') continue;
      achou++;
      expect(folgaMinima(g, plano.waypoints_W)).toBeGreaterThanOrEqual(0.1 - 1e-9);
    }
    expect(achou).toBeGreaterThan(3);
  });

  it('margem grande demais fecha a passagem de 1 m', () => {
    const c = cenarioParede();
    expect(planejar(c.mundo, c.largada, c.chegada, { margem: 0.55 }).motivo).toBe('sem-caminho');
  });
});
