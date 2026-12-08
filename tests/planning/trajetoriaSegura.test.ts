import { describe, expect, it } from 'vitest';
import { distancia, vec3, type Vec3 } from '../../src/core/vec3';
import { segmentoLivre } from '../../src/planning/linhaDeVisada';
import { trajetoriaNosLimites } from '../../src/planning/limitesTrajetoria';
import {
  OPCOES_TRAJETORIA_PADRAO,
  subdividir,
  trajetoriaSegura,
  trechosEmColisao,
} from '../../src/planning/trajetoriaSegura';
import { GradeVoxels } from '../../src/world/gradeVoxels';

describe('subdividir', () => {
  it('divide só os segmentos longos, em partes iguais e na mesma reta', () => {
    const p = subdividir([vec3(0, 0, 0), vec3(3, 0, 0), vec3(3, 0.5, 0)], 1);
    expect(p).toEqual([
      vec3(0, 0, 0),
      vec3(1, 0, 0),
      vec3(2, 0, 0),
      vec3(3, 0, 0),
      vec3(3, 0.5, 0),
    ]);
  });
});

/**
 * Curva em "L" com um pilar do lado de FORA da curva, logo depois dela. O
 * caminho reto passa a 0,3 m do pilar, mas a trajetória suave passa pelo
 * waypoint ainda andando e "abre" a curva (~0,3 m), indo na direção dele.
 */
function curvaEmL() {
  const g = new GradeVoxels({ nx: 12, ny: 12, nz: 4 }, 0.5); // x, y ∈ [−3, 3]
  // pilar ocupando x ∈ [1, 1,5], y ∈ [−0,5, 0]
  for (let k = 0; k < 4; k++) g.definir(8, 5, k, true);
  const margem = 0.15;
  const livre = (a: Vec3, b: Vec3) => segmentoLivre(g, margem, a, b, true);
  const pontos = [vec3(-2.5, 0.2, 1), vec3(0.7, 0.2, 1), vec3(0.7, -2.5, 1)];
  return { g, livre, pontos };
}

describe('trajetoriaSegura', () => {
  it('o caminho reto é livre, mas a curva suave (sem correção) bate na quina', () => {
    const { livre, pontos } = curvaEmL();
    expect(livre(pontos[0]!, pontos[1]!) && livre(pontos[1]!, pontos[2]!)).toBe(true);
    const tr = trajetoriaNosLimites(pontos, OPCOES_TRAJETORIA_PADRAO.limites);
    expect(trechosEmColisao(tr, livre, 0.02).length).toBeGreaterThan(0);
  });

  it('corrige inserindo waypoints até não bater', () => {
    const { livre, pontos } = curvaEmL();
    const r = trajetoriaSegura(pontos, livre, { trechoMax: 100 });
    expect(r.colide).toBe(false);
    expect(r.inseridos).toBeGreaterThan(0);
    expect(trechosEmColisao(r.trajetoria, livre, 0.005)).toEqual([]);
    // os waypoints originais continuam lá, na ordem
    let j = 0;
    for (const p of r.waypoints_W) if (j < pontos.length && distancia(p, pontos[j]!) < 1e-12) j++;
    expect(j).toBe(pontos.length);
  });

  it('sem obstáculo não insere nada', () => {
    const r = trajetoriaSegura([vec3(0, 0, 1), vec3(2, 1, 1), vec3(3, 3, 2)], () => true);
    expect(r.inseridos).toBe(0);
    expect(r.iteracoes).toBe(0);
  });
});
