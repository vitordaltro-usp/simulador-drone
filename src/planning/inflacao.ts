import { expandirCaixa, pontoNaCaixa } from '../world/geometria';
import { GradeVoxels } from '../world/gradeVoxels';

/**
 * Inflação dos obstáculos: monta o "espaço de configuração" (C-space).
 *
 * Ideia: em vez de planejar para um drone com tamanho no meio de obstáculos,
 * engordamos os obstáculos pela margem de segurança e planejamos para um
 * PONTO. Se o ponto fica fora dos obstáculos engordados, o drone real fica a
 * pelo menos `margem` de qualquer obstáculo de verdade.
 *
 * Regra usada: cada voxel ocupado vira uma caixa aumentada de `margem` para
 * todos os lados. Uma célula fica bloqueada no C-space se o seu CENTRO cai
 * dentro de alguma dessas caixas. (Caixa em vez de esfera: os cantos ficam
 * "quadrados", o que é um pouco mais conservador e bem mais simples.)
 *
 * Por que isso combina com o A* sem cortar quinas (ver aEstrela.ts): cada
 * caixa engordada tem lado ≥ res, então se ela encostar no cubo formado
 * pelos centros de células vizinhas, ela necessariamente contém um desses
 * centros. Logo, se todos os centros de um passo estão livres, o segmento
 * do passo inteiro está livre. Demonstração em docs/fase3-planejamento.md.
 *
 * Com `chao = true`, o chão (z = 0) também conta como obstáculo: células com
 * centro abaixo de `margem` ficam bloqueadas.
 */
export function inflar(mapa: GradeVoxels, margem: number, chao = true): GradeVoxels {
  if (margem < 0) throw new Error('margem negativa');
  const inflado = mapa.clonar();
  const { nx, ny, nz } = mapa.dims;
  // Quantas células para cada lado a margem pode alcançar.
  const alcance = Math.ceil(margem / mapa.resolucao);

  for (const c of mapa.ocupadas()) {
    const caixa = expandirCaixa(mapa.caixa(c), margem);
    for (let k = c.k - alcance; k <= c.k + alcance; k++) {
      for (let j = c.j - alcance; j <= c.j + alcance; j++) {
        for (let i = c.i - alcance; i <= c.i + alcance; i++) {
          if (!mapa.dentro(i, j, k)) continue;
          if (pontoNaCaixa(mapa.centro({ i, j, k }), caixa)) inflado.definir(i, j, k, true);
        }
      }
    }
  }

  if (chao) {
    const zChao = mapa.origem_W.z;
    for (let k = 0; k < nz; k++) {
      if (mapa.centro({ i: 0, j: 0, k }).z - zChao >= margem) break;
      for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) inflado.definir(i, j, k, true);
    }
  }
  return inflado;
}
