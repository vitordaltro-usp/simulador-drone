import { describe, expect, it } from 'vitest';
import { deEixoAngulo, IDENTIDADE } from '../../src/core/quat';
import { EZ, norma, vec3 } from '../../src/core/vec3';
import {
  direcoesLidar,
  Lidar,
  LIDAR_PADRAO,
  pontoDoFeixe,
  PRESETS_LIDAR,
} from '../../src/perception/lidar';
import { GradeVoxels } from '../../src/world/gradeVoxels';

describe('LIDAR', () => {
  it('padrão: 120 × 16 feixes unitários, de −25° a +25°', () => {
    const d = direcoesLidar(LIDAR_PADRAO);
    expect(d).toHaveLength(1920);
    for (const v of d) expect(norma(v)).toBeCloseTo(1);
    const el = d.map((v) => (Math.asin(v.z) * 180) / Math.PI);
    expect(Math.min(...el)).toBeCloseTo(-25);
    expect(Math.max(...el)).toBeCloseTo(25);
  });

  it('multi-ranger: 5 feixes', () => {
    expect(direcoesLidar(PRESETS_LIDAR['Multi-ranger (5 feixes)']!)).toHaveLength(5);
  });

  it('sem ruído, mede a distância exata até a parede (e gira com o drone)', () => {
    const g = new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5, vec3(0, 0, 0));
    for (let k = 0; k < 4; k++) for (let j = 0; j < 10; j++) g.definir(8, j, k, true); // x = 4
    const cfg = {
      ...LIDAR_PADRAO,
      ruido: 0,
      direcoes_B: [vec3(1, 0, 0)],
    };
    const lidar = new Lidar(cfg);
    const pos = vec3(1, 2.5, 1);
    const v = lidar.varrer(pos, IDENTIDADE, g, 0);
    expect(v.tipos[0]).toBe('parede');
    expect(v.distancias[0]).toBeCloseTo(3);
    expect(pontoDoFeixe(v, 0).x).toBeCloseTo(4);

    // Girado 90° em guinada, o feixe "para a frente" aponta para o norte: nada.
    const girado = lidar.varrer(pos, deEixoAngulo(EZ, Math.PI / 2), g, 0);
    expect(girado.tipos[0]).toBe('nada');
    expect(girado.distancias[0]).toBe(cfg.alcance);
  });

  it('o ruído tem o desvio-padrão pedido e não tem viés', () => {
    const g = new GradeVoxels({ nx: 10, ny: 10, nz: 4 }, 0.5, vec3(0, 0, 0));
    for (let k = 0; k < 4; k++) for (let j = 0; j < 10; j++) g.definir(8, j, k, true);
    const lidar = new Lidar({ ...LIDAR_PADRAO, ruido: 0.05, direcoes_B: [vec3(1, 0, 0)] }, 7);
    const xs: number[] = [];
    for (let n = 0; n < 4000; n++)
      xs.push(lidar.varrer(vec3(1, 2.5, 1), IDENTIDADE, g, 0).distancias[0]!);
    const media = xs.reduce((s, x) => s + x, 0) / xs.length;
    const dp = Math.sqrt(xs.reduce((s, x) => s + (x - media) ** 2, 0) / xs.length);
    expect(media).toBeCloseTo(3, 2);
    expect(dp).toBeCloseTo(0.05, 2);
  });
});
