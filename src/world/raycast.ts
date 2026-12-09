import type { Vec3 } from '../core/vec3';
import type { GradeVoxels } from './gradeVoxels';

/**
 * Percurso de um raio pela grade de voxels (Amanatides & Woo, 1987, "A Fast
 * Voxel Traversal Algorithm for Ray Tracing").
 *
 * A ideia: em vez de andar pelo raio em passos pequenos (e correr o risco de
 * pular uma quina), andamos de FACE em FACE. Para cada eixo guardamos
 *   tMax[eixo]   o t em que o raio cruza a próxima face desse eixo
 *   tDelta[eixo] quanto t custa atravessar uma célula inteira nesse eixo
 * e a cada passo vamos para a vizinha do eixo com o menor tMax. Cada célula
 * tocada pelo raio é visitada exatamente uma vez, em ordem.
 *
 * O raio é origem + t·dir, com `dir` UNITÁRIO (então t é a distância em m).
 * `visitar(n, tEntrada)` recebe o índice linear da célula e o t em que o
 * raio entrou nela; devolve false para parar. Células fora da grade não são
 * visitadas: o percurso termina quando o raio sai dela.
 */
export function percorrerRaio(
  grade: GradeVoxels,
  origem: Vec3,
  dir: Vec3,
  tFim: number,
  visitar: (n: number, tEntrada: number) => boolean,
): void {
  const r = grade.resolucao;
  const o = grade.origem_W;
  const { nx, ny, nz } = grade.dims;

  // Se a origem está fora da grade, começa no ponto em que o raio entra nela.
  let t0 = 0;
  if (!grade.dentro(...celulaDoPonto(grade, origem))) {
    const e = entradaNaCaixa(grade, origem, dir);
    if (e === null || e > tFim) return;
    t0 = e + 1e-9;
  }
  const px = origem.x + dir.x * t0;
  const py = origem.y + dir.y * t0;
  const pz = origem.z + dir.z * t0;
  let i = Math.min(nx - 1, Math.max(0, Math.floor((px - o.x) / r)));
  let j = Math.min(ny - 1, Math.max(0, Math.floor((py - o.y) / r)));
  let k = Math.min(nz - 1, Math.max(0, Math.floor((pz - o.z) / r)));

  const passoX = dir.x > 0 ? 1 : -1;
  const passoY = dir.y > 0 ? 1 : -1;
  const passoZ = dir.z > 0 ? 1 : -1;
  // t (a partir da origem do raio) em que cruza a próxima face de cada eixo
  const proxFace = (p: number, c: number, passo: number, base: number) =>
    base + (c + (passo > 0 ? 1 : 0)) * r - p;
  let tMaxX = dir.x !== 0 ? t0 + proxFace(px, i, passoX, o.x) / dir.x : Infinity;
  let tMaxY = dir.y !== 0 ? t0 + proxFace(py, j, passoY, o.y) / dir.y : Infinity;
  let tMaxZ = dir.z !== 0 ? t0 + proxFace(pz, k, passoZ, o.z) / dir.z : Infinity;
  const tDeltaX = dir.x !== 0 ? r / Math.abs(dir.x) : Infinity;
  const tDeltaY = dir.y !== 0 ? r / Math.abs(dir.y) : Infinity;
  const tDeltaZ = dir.z !== 0 ? r / Math.abs(dir.z) : Infinity;

  let tEntrada = t0;
  for (;;) {
    if (!visitar(i + nx * (j + ny * k), tEntrada)) return;
    if (tMaxX <= tMaxY && tMaxX <= tMaxZ) {
      if (tMaxX > tFim) return;
      tEntrada = tMaxX;
      i += passoX;
      tMaxX += tDeltaX;
      if (i < 0 || i >= nx) return;
    } else if (tMaxY <= tMaxZ) {
      if (tMaxY > tFim) return;
      tEntrada = tMaxY;
      j += passoY;
      tMaxY += tDeltaY;
      if (j < 0 || j >= ny) return;
    } else {
      if (tMaxZ > tFim) return;
      tEntrada = tMaxZ;
      k += passoZ;
      tMaxZ += tDeltaZ;
      if (k < 0 || k >= nz) return;
    }
  }
}

function celulaDoPonto(g: GradeVoxels, p: Vec3): [number, number, number] {
  const c = g.celulaDe(p);
  return [c.i, c.j, c.k];
}

/** t em que o raio entra na caixa da grade (método das placas), ou null. */
function entradaNaCaixa(g: GradeVoxels, p: Vec3, d: Vec3): number | null {
  const { min, max } = g.limites;
  let tEnt = 0;
  let tSai = Infinity;
  for (const eixo of ['x', 'y', 'z'] as const) {
    if (d[eixo] === 0) {
      if (p[eixo] < min[eixo] || p[eixo] > max[eixo]) return null;
      continue;
    }
    let a = (min[eixo] - p[eixo]) / d[eixo];
    let b = (max[eixo] - p[eixo]) / d[eixo];
    if (a > b) [a, b] = [b, a];
    tEnt = Math.max(tEnt, a);
    tSai = Math.min(tSai, b);
  }
  return tEnt <= tSai ? tEnt : null;
}

export type TipoRetorno = 'parede' | 'chao' | 'nada';

export interface Retorno {
  /** distância até o que o raio tocou (ou o alcance, se não tocou nada), m */
  distancia: number;
  tipo: TipoRetorno;
}

/**
 * Lança um raio no MUNDO verdadeiro: devolve a distância até o primeiro
 * voxel ocupado ou até o chão (plano z = base da grade), o que vier antes,
 * dentro do alcance. É a "física" do LIDAR; só o sensor chama isto.
 */
export function lancarRaio(mundo: GradeVoxels, origem: Vec3, dir: Vec3, alcance: number): Retorno {
  const zChao = mundo.origem_W.z;
  const tChao = dir.z < 0 ? (origem.z - zChao) / -dir.z : Infinity;
  const tLimite = Math.min(alcance, tChao);
  let tParede = Infinity;
  percorrerRaio(mundo, origem, dir, tLimite, (n, tEntrada) => {
    if (mundo.celulas[n] === 1) {
      tParede = tEntrada;
      return false;
    }
    return true;
  });
  if (tParede <= tLimite) return { distancia: tParede, tipo: 'parede' };
  if (tChao <= alcance) return { distancia: tChao, tipo: 'chao' };
  return { distancia: alcance, tipo: 'nada' };
}
