import type { Vec3 } from '../core/vec3';
import { distanciaPontoCaixa } from './geometria';
import type { GradeVoxels, Indice3 } from './gradeVoxels';

/**
 * Raio da esfera que envolve o Crazyflie 2.0: braço de 46 mm até o eixo do
 * motor + hélice de 23 mm de raio ≈ 69 mm. Arredondado para 7 cm.
 */
export const RAIO_COLISAO_CRAZYFLIE = 0.07;

/**
 * Colisão drone × voxels: o drone é uma esfera de raio `raio` em `centro_W`.
 * Devolve o primeiro voxel ocupado que a esfera toca, ou null.
 *
 * Só olha as células da caixa que envolve a esfera, então custa poucas
 * operações por passo de física. Usa o MUNDO verdadeiro (é física, não
 * planejamento).
 */
export function voxelEmColisao(grade: GradeVoxels, centro_W: Vec3, raio: number): Indice3 | null {
  const min = grade.celulaDe({ x: centro_W.x - raio, y: centro_W.y - raio, z: centro_W.z - raio });
  const max = grade.celulaDe({ x: centro_W.x + raio, y: centro_W.y + raio, z: centro_W.z + raio });
  for (let k = min.k; k <= max.k; k++) {
    for (let j = min.j; j <= max.j; j++) {
      for (let i = min.i; i <= max.i; i++) {
        if (!grade.ocupado(i, j, k)) continue;
        const c = { i, j, k };
        if (distanciaPontoCaixa(centro_W, grade.caixa(c)) < raio) return c;
      }
    }
  }
  return null;
}
