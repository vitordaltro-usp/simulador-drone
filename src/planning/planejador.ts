import { distancia, type Vec3 } from '../core/vec3';
import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { aEstrela, type MotivoAEstrela, type NomeHeuristica } from './aEstrela';
import { inflar } from './inflacao';
import { segmentoLivre, simplificarCaminho } from './linhaDeVisada';

/**
 * Planejador global da Fase 3: inflação → A* → simplificação.
 *
 * Recebe o MAPA DE CRENÇA (o que o drone acha que sabe do mundo), nunca o
 * mundo verdadeiro (regra da arquitetura, seção 3 do escopo). Na Fase 3 os
 * dois são iguais; na Fase 5 a crença passa a vir dos sensores.
 */

export interface OpcoesPlanejador {
  /** distância mínima entre o centro do drone e qualquer obstáculo, m */
  margem: number;
  heuristica: NomeHeuristica;
  /** tratar o chão como obstáculo (com a mesma margem) */
  chao: boolean;
  registrarExpandidas: boolean;
}

export const OPCOES_PLANEJADOR_PADRAO: OpcoesPlanejador = {
  margem: 0.15,
  heuristica: 'octil',
  chao: true,
  registrarExpandidas: false,
};

export interface Plano {
  motivo: MotivoAEstrela;
  /** células do A* (da largada à chegada) */
  celulas: Indice3[];
  /** centros das células do A*, m */
  caminhoBruto_W: Vec3[];
  /** caminho simplificado por linha de visada: os waypoints a seguir */
  waypoints_W: Vec3[];
  /** comprimentos, m */
  comprimentoBruto: number;
  comprimento: number;
  expandidas: number;
  ordemExpansao: number[];
  /** o C-space usado (para desenhar) */
  cspace: GradeVoxels;
}

export function comprimento(pontos: readonly Vec3[]): number {
  let s = 0;
  for (let i = 1; i < pontos.length; i++) s += distancia(pontos[i - 1]!, pontos[i]!);
  return s;
}

export function planejar(
  crenca: GradeVoxels,
  largada: Indice3,
  chegada: Indice3,
  opcoes: Partial<OpcoesPlanejador> = {},
): Plano {
  const o = { ...OPCOES_PLANEJADOR_PADRAO, ...opcoes };
  const cspace = inflar(crenca, o.margem, o.chao);
  const r = aEstrela(cspace, largada, chegada, {
    heuristica: o.heuristica,
    registrarExpandidas: o.registrarExpandidas,
  });
  const caminhoBruto_W = r.caminho.map((c) => crenca.centro(c));
  const waypoints_W = simplificarCaminho(caminhoBruto_W, (a, b) =>
    segmentoLivre(crenca, o.margem, a, b, o.chao),
  );
  return {
    motivo: r.motivo,
    celulas: r.caminho,
    caminhoBruto_W,
    waypoints_W,
    comprimentoBruto: comprimento(caminhoBruto_W),
    comprimento: comprimento(waypoints_W),
    expandidas: r.expandidas,
    ordemExpansao: r.ordemExpansao,
    cspace,
  };
}
