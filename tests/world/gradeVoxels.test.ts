import { describe, expect, it } from 'vitest';
import { vec3 } from '../../src/core/vec3';
import {
  CENARIOS_PRONTOS,
  cenarioDeJSON,
  cenarioParaJSON,
  cenarioParede,
} from '../../src/world/cenario';
import { RAIO_COLISAO_CRAZYFLIE, voxelEmColisao } from '../../src/world/colisao';
import { segmentoTocaCaixa } from '../../src/world/geometria';
import { GradeVoxels, reamostrar } from '../../src/world/gradeVoxels';

describe('grade de voxels', () => {
  const g = new GradeVoxels({ nx: 4, ny: 3, nz: 2 }, 0.5);

  it('é centrada em x = y = 0 com o chão em z = 0', () => {
    expect(g.origem_W).toEqual(vec3(-1, -0.75, 0));
    expect(g.centro({ i: 0, j: 0, k: 0 })).toEqual(vec3(-0.75, -0.5, 0.25));
  });

  it('índice linear e célula são inversos', () => {
    for (let n = 0; n < g.total; n++) {
      const c = g.celulaDoIndice(n);
      expect(g.indice(c.i, c.j, c.k)).toBe(n);
    }
  });

  it('celulaDe(centro(c)) = c', () => {
    const c = { i: 3, j: 1, k: 1 };
    expect(g.celulaDe(g.centro(c))).toEqual(c);
  });

  it('fora da grade conta como livre e não pode ser escrito', () => {
    g.definir(10, 0, 0, true);
    expect(g.ocupado(10, 0, 0)).toBe(false);
    expect(g.contarOcupadas()).toBe(0);
  });

  it('reamostrar para metade da resolução preserva o volume ocupado', () => {
    const a = new GradeVoxels({ nx: 4, ny: 4, nz: 2 }, 0.5);
    a.definir(1, 2, 0, true);
    const b = reamostrar(a, 0.25);
    expect(b.dims).toEqual({ nx: 8, ny: 8, nz: 4 });
    expect(b.contarOcupadas()).toBe(8);
    expect(b.ocupado(2, 4, 0) && b.ocupado(3, 5, 1)).toBe(true);
  });
});

describe('geometria', () => {
  const caixa = { min: vec3(0, 0, 0), max: vec3(1, 1, 1) };
  it('segmento atravessando, passando ao lado e paralelo', () => {
    expect(segmentoTocaCaixa(vec3(-1, 0.5, 0.5), vec3(2, 0.5, 0.5), caixa)).toBe(true);
    expect(segmentoTocaCaixa(vec3(-1, 1.5, 0.5), vec3(2, 1.5, 0.5), caixa)).toBe(false);
    expect(segmentoTocaCaixa(vec3(-1, -1, 0.5), vec3(0.4, 0.4, 0.5), caixa)).toBe(true);
    expect(segmentoTocaCaixa(vec3(-1, -1, 0.5), vec3(-0.1, -0.1, 0.5), caixa)).toBe(false);
    // diagonal que passa raspando fora do canto
    expect(segmentoTocaCaixa(vec3(-0.6, 0.5, 0.5), vec3(0.5, -0.6, 0.5), caixa)).toBe(false);
  });
});

describe('colisão drone × voxels', () => {
  const g = new GradeVoxels({ nx: 4, ny: 4, nz: 4 }, 0.5);
  g.definir(2, 2, 1, true); // caixa [0, 0.5] × [0, 0.5] × [0.5, 1]
  const r = RAIO_COLISAO_CRAZYFLIE;
  it('detecta quando a esfera encosta e não antes', () => {
    expect(voxelEmColisao(g, vec3(-r - 0.001, 0.25, 0.75), r)).toBeNull();
    expect(voxelEmColisao(g, vec3(-r + 0.001, 0.25, 0.75), r)).toEqual({ i: 2, j: 2, k: 1 });
    // pelo canto: distância até o canto (0, 0, 0.5) é |(−d, −d, 0)| = d·√2
    const d = r / Math.SQRT2;
    expect(voxelEmColisao(g, vec3(-d - 0.001, -d - 0.001, 0.4), r)).toBeNull();
  });
});

describe('cenários em JSON', () => {
  it('ida e volta preserva tudo', () => {
    const c = cenarioParede();
    const json = JSON.parse(JSON.stringify(cenarioParaJSON(c)));
    const d = cenarioDeJSON(json);
    expect(d.nome).toBe(c.nome);
    expect(d.largada).toEqual(c.largada);
    expect(d.chegada).toEqual(c.chegada);
    expect(Array.from(d.mundo.celulas)).toEqual(Array.from(c.mundo.celulas));
    expect(d.mundo.origem_W).toEqual(c.mundo.origem_W);
  });

  it('recusa arquivos inválidos com mensagem clara', () => {
    expect(() => cenarioDeJSON({})).toThrow(/não é um cenário/);
    const ok = cenarioParaJSON(cenarioParede());
    expect(() => cenarioDeJSON({ ...ok, versao: 2 })).toThrow(/versão/);
    expect(() => cenarioDeJSON({ ...ok, blocos: [[99, 0, 0]] })).toThrow(/fora da grade/);
    expect(() => cenarioDeJSON({ ...ok, dims: [1.5, 2, 3] })).toThrow(/inteiros/);
  });

  it('cenários prontos têm largada e chegada livres', () => {
    for (const [nome, criar] of Object.entries(CENARIOS_PRONTOS)) {
      const c = criar();
      expect(c.mundo.ocupado(c.largada.i, c.largada.j, c.largada.k), nome).toBe(false);
      expect(c.mundo.ocupado(c.chegada.i, c.chegada.j, c.chegada.k), nome).toBe(false);
    }
  });
});
