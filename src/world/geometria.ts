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

/**
 * Cápsula VERTICAL (Fase 5): um segmento vertical "engordado" por `raio`.
 * Serve para os obstáculos dinâmicos: um pássaro é uma esfera (altura 0) e
 * uma pessoa é um cilindro de pé com pontas arredondadas.
 *
 *   eixo: de `base_W` até `base_W + altura·ẑ`
 *   superfície: tudo a `raio` do eixo
 *
 * Por ser vertical, as distâncias se separam num pedaço horizontal e num
 * vertical, o que deixa as contas abaixo exatas e baratas.
 */
export interface CapsulaVertical {
  /** ponto de baixo do eixo, m (ENU) */
  base_W: Vec3;
  /** comprimento do eixo, m (0 = esfera) */
  altura: number;
  raio: number;
}

/** Quanto falta para o intervalo [lo, hi] conter v (0 se já contém). */
const foraDoIntervalo = (v: number, lo: number, hi: number): number => Math.max(lo - v, 0, v - hi);

/** Ponto do eixo da cápsula mais perto de p. */
export function pontoNoEixo(p: Vec3, c: CapsulaVertical): Vec3 {
  const z = Math.min(Math.max(p.z, c.base_W.z), c.base_W.z + c.altura);
  return { x: c.base_W.x, y: c.base_W.y, z };
}

/** Distância do ponto à SUPERFÍCIE da cápsula (negativa se estiver dentro). */
export function distanciaPontoCapsula(p: Vec3, c: CapsulaVertical): number {
  const dz = foraDoIntervalo(p.z, c.base_W.z, c.base_W.z + c.altura);
  return Math.hypot(p.x - c.base_W.x, p.y - c.base_W.y, dz) - c.raio;
}

/**
 * Distância entre a caixa e a superfície da cápsula (negativa se a caixa
 * entra nela). Horizontal: do eixo (um ponto no plano xy) ao retângulo da
 * caixa. Vertical: o vão entre [z do eixo] e [z da caixa]. Como o eixo é
 * vertical, essas duas partes são independentes e a distância é a hipotenusa.
 */
export function distanciaCaixaCapsula(cx: Caixa, c: CapsulaVertical): number {
  const dx = foraDoIntervalo(c.base_W.x, cx.min.x, cx.max.x);
  const dy = foraDoIntervalo(c.base_W.y, cx.min.y, cx.max.y);
  const z0 = c.base_W.z;
  const z1 = z0 + c.altura;
  const dz = Math.max(cx.min.z - z1, 0, z0 - cx.max.z);
  return Math.hypot(dx, dy, dz) - c.raio;
}
