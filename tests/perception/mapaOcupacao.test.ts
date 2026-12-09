import { describe, expect, it } from 'vitest';
import { IDENTIDADE } from '../../src/core/quat';
import { vec3 } from '../../src/core/vec3';
import { Lidar, LIDAR_PADRAO } from '../../src/perception/lidar';
import { MapaOcupacao, qualidadeMapa } from '../../src/perception/mapaOcupacao';
import { GradeVoxels } from '../../src/world/gradeVoxels';

function mundoComParede(): GradeVoxels {
  const g = new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5, vec3(0, 0, 0));
  for (let k = 0; k < 4; k++) for (let j = 0; j < 10; j++) g.definir(8, j, k, true); // x ∈ [4; 4,5]
  return g;
}

describe('mapa de ocupação (log-odds)', () => {
  it('um feixe: células atravessadas ficam livres, a da parede ocupada', () => {
    const mundo = mundoComParede();
    const mapa = new MapaOcupacao(mundo);
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0, direcoes_B: [vec3(1, 0, 0)] });
    const m = mapa.integrar(lidar.varrer(vec3(1.25, 2.25, 1.25), IDENTIDADE, mundo, 0));
    const g = mapa.grade;
    for (let i = 2; i <= 7; i++) expect(mapa.estado(g.indice(i, 4, 2))).toBe('livre');
    expect(mapa.estado(g.indice(8, 4, 2))).toBe('ocupada');
    expect(mapa.estado(g.indice(9, 4, 2))).toBe('desconhecida'); // atrás da parede
    expect(m.novasOcupadas).toEqual([g.indice(8, 4, 2)]);
    expect(g.ocupado(8, 4, 2)).toBe(true);
    expect(mapa.probabilidade(g.indice(8, 4, 2))).toBeCloseTo(0.7);
  });

  it('cada célula muda no máximo uma vez por varredura e o log-odds satura', () => {
    const mundo = mundoComParede();
    const mapa = new MapaOcupacao(mundo);
    // 1920 feixes passam várias vezes pelas células perto do drone...
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0 });
    mapa.integrar(lidar.varrer(vec3(1.25, 2.25, 1.25), IDENTIDADE, mundo, 0));
    const perto = mapa.grade.indice(3, 4, 2);
    // ...mas só uma atualização de "livre" (ln 0,4/0,6) cada.
    expect(mapa.L[perto]).toBeCloseTo(Math.log(0.4 / 0.6));
    for (let n = 0; n < 30; n++)
      mapa.integrar(lidar.varrer(vec3(1.25, 2.25, 1.25), IDENTIDADE, mundo, 0));
    expect(mapa.L[perto]).toBeCloseTo(mapa.config.lMin);
    expect(mapa.L[mapa.grade.indice(8, 4, 2)]).toBeCloseTo(mapa.config.lMax);
  });

  it('o chão não vira parede', () => {
    const mundo = new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5, vec3(0, 0, 0));
    const mapa = new MapaOcupacao(mundo);
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0.03 }, 3);
    for (let n = 0; n < 20; n++)
      mapa.integrar(lidar.varrer(vec3(2.5, 2.5, 0.6), IDENTIDADE, mundo, n * 0.1));
    expect(mapa.grade.contarOcupadas()).toBe(0);
  });

  it('com ruído, várias varreduras: mapa igual ao mundo na região vista', () => {
    const mundo = mundoComParede();
    const mapa = new MapaOcupacao(mundo);
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0.02 }, 5);
    for (let n = 0; n < 20; n++)
      mapa.integrar(lidar.varrer(vec3(1.25, 2.6, 1.1), IDENTIDADE, mundo, n * 0.1));
    const q = qualidadeMapa(mapa, mundo);
    expect(q.falsasParedes).toBe(0);
    expect(q.falsosLivres).toBe(0);
    expect(q.superficiesVistasDescobertas / q.superficiesVistas).toBeGreaterThan(0.95);
    // a célula do próprio drone é sempre livre
    const c = mapa.grade.celulaDe(vec3(1.25, 2.6, 1.1));
    expect(mapa.estado(mapa.grade.indice(c.i, c.j, c.k))).toBe('livre');
  });

  it('muda de ideia: uma parede que some é apagada pelos feixes que passam', () => {
    const mundo = mundoComParede();
    const mapa = new MapaOcupacao(mundo);
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0 });
    const pos = vec3(1.25, 2.25, 1.25);
    for (let n = 0; n < 5; n++) mapa.integrar(lidar.varrer(pos, IDENTIDADE, mundo, 0));
    const idx = mapa.grade.indice(8, 4, 2);
    expect(mapa.estado(idx)).toBe('ocupada');
    const vazio = new GradeVoxels(mundo.dims, mundo.resolucao, mundo.origem_W);
    let liberou = false;
    for (let n = 0; n < 20 && !liberou; n++)
      liberou = mapa.integrar(lidar.varrer(pos, IDENTIDADE, vazio, 0)).liberadas.includes(idx);
    expect(liberou).toBe(true);
  });
});
