import type { Vec3 } from '../core/vec3';
import { expandirCaixa, pontoNaCaixa, segmentoTocaCaixa } from '../world/geometria';
import type { GradeVoxels } from '../world/gradeVoxels';

/**
 * Linha de visada e simplificação do caminho.
 *
 * O caminho do A* anda de centro em centro de célula, em zigue-zague de 45°.
 * Para o drone, o melhor é ir em linha reta sempre que possível. A
 * simplificação remove pontos intermediários enquanto o segmento reto entre
 * os que sobram estiver livre.
 */

/**
 * O segmento AB passa a pelo menos `margem` (na métrica da caixa) de todos os
 * voxels ocupados de `mapa`? Usa o mapa ORIGINAL (não inflado) e testa o
 * segmento contra cada voxel ocupado engordado pela margem; é a mesma regra
 * da inflação (inflacao.ts), só que exata para o segmento todo.
 *
 * Só olha os voxels na caixa que envolve o segmento + margem.
 * Com `chao = true`, o segmento também precisa ficar `margem` acima do chão.
 */
export function segmentoLivre(
  mapa: GradeVoxels,
  margem: number,
  a: Vec3,
  b: Vec3,
  chao = true,
): boolean {
  const lim = mapa.limites;
  // A grade é convexa: se as duas pontas estão dentro, o segmento todo está.
  if (!pontoNaCaixa(a, lim) || !pontoNaCaixa(b, lim)) return false;
  if (chao && Math.min(a.z, b.z) < lim.min.z + margem) return false;

  const lo = mapa.celulaDe({
    x: Math.min(a.x, b.x) - margem,
    y: Math.min(a.y, b.y) - margem,
    z: Math.min(a.z, b.z) - margem,
  });
  const hi = mapa.celulaDe({
    x: Math.max(a.x, b.x) + margem,
    y: Math.max(a.y, b.y) + margem,
    z: Math.max(a.z, b.z) + margem,
  });
  for (let k = lo.k; k <= hi.k; k++) {
    for (let j = lo.j; j <= hi.j; j++) {
      for (let i = lo.i; i <= hi.i; i++) {
        if (!mapa.ocupado(i, j, k)) continue;
        if (segmentoTocaCaixa(a, b, expandirCaixa(mapa.caixa({ i, j, k }), margem))) return false;
      }
    }
  }
  return true;
}

/**
 * Simplificação gulosa por linha de visada:
 *   1. começa com a "âncora" no primeiro ponto;
 *   2. avança enquanto a âncora ainda "enxerga" o próximo ponto;
 *   3. quando deixa de enxergar, o último ponto visível vira waypoint e nova âncora.
 * Primeiro e último pontos sempre ficam. O resultado não é necessariamente o
 * menor caminho possível (isso seria o Theta*), mas fica bem perto e é O(n)
 * testes de segmento.
 */
export function simplificarCaminho(
  pontos: readonly Vec3[],
  livre: (a: Vec3, b: Vec3) => boolean,
): Vec3[] {
  if (pontos.length <= 2) return [...pontos];
  const saida: Vec3[] = [pontos[0]!];
  let ancora = 0;
  for (let i = 2; i < pontos.length; i++) {
    if (!livre(pontos[ancora]!, pontos[i]!)) {
      // pontos[i − 1] era o último visível a partir da âncora
      ancora = i - 1;
      saida.push(pontos[ancora]!);
    }
  }
  saida.push(pontos[pontos.length - 1]!);
  return saida;
}
