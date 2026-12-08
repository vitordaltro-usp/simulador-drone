import type { Vec3 } from '../core/vec3';
import type { Caixa } from './gradeVoxels';

/**
 * Testes geométricos com caixas alinhadas aos eixos (AABB), usados pela
 * colisão (esfera × voxel) e pela linha de visada (segmento × voxel inflado).
 */

/** Caixa aumentada de `margem` em todas as direções (soma de Minkowski com um cubo). */
export function expandirCaixa(c: Caixa, margem: number): Caixa {
  return {
    min: { x: c.min.x - margem, y: c.min.y - margem, z: c.min.z - margem },
    max: { x: c.max.x + margem, y: c.max.y + margem, z: c.max.z + margem },
  };
}

export function pontoNaCaixa(p: Vec3, c: Caixa): boolean {
  return (
    p.x >= c.min.x &&
    p.x <= c.max.x &&
    p.y >= c.min.y &&
    p.y <= c.max.y &&
    p.z >= c.min.z &&
    p.z <= c.max.z
  );
}

/** Distância do ponto à caixa (0 se estiver dentro). */
export function distanciaPontoCaixa(p: Vec3, c: Caixa): number {
  const dx = Math.max(c.min.x - p.x, 0, p.x - c.max.x);
  const dy = Math.max(c.min.y - p.y, 0, p.y - c.max.y);
  const dz = Math.max(c.min.z - p.z, 0, p.z - c.max.z);
  return Math.hypot(dx, dy, dz);
}

/**
 * O segmento AB toca a caixa? Método das "placas" (slabs): o segmento é
 * P(t) = A + t·(B − A), t ∈ [0, 1]. Para cada eixo, calculamos o intervalo de
 * t em que P está entre os dois planos da caixa naquele eixo. O segmento toca
 * a caixa se os três intervalos (e [0, 1]) têm um pedaço em comum.
 * Encostar na superfície conta como tocar (teste conservador).
 */
export function segmentoTocaCaixa(a: Vec3, b: Vec3, c: Caixa): boolean {
  let tMin = 0;
  let tMax = 1;
  const eixos = [
    [a.x, b.x - a.x, c.min.x, c.max.x],
    [a.y, b.y - a.y, c.min.y, c.max.y],
    [a.z, b.z - a.z, c.min.z, c.max.z],
  ] as const;
  for (const [p0, d, lo, hi] of eixos) {
    if (Math.abs(d) < 1e-12) {
      // Segmento paralelo a essas placas: ou está entre elas o tempo todo, ou nunca.
      if (p0 < lo || p0 > hi) return false;
    } else {
      let t1 = (lo - p0) / d;
      let t2 = (hi - p0) / d;
      if (t1 > t2) [t1, t2] = [t2, t1];
      tMin = Math.max(tMin, t1);
      tMax = Math.min(tMax, t2);
      if (tMin > tMax) return false;
    }
  }
  return true;
}
