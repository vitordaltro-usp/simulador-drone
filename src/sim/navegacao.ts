import { LIMITES_3D_PADRAO, type LimitesCascata3D } from '../control/cascata3d';
import { vec3, type Vec3 } from '../core/vec3';
import { G } from '../physics/quadricoptero';
import type { LimitesTrajetoria } from '../planning/limitesTrajetoria';
import {
  OPCOES_TRAJETORIA_PADRAO,
  trajetoriaSegura,
  type OpcoesTrajetoriaSegura,
  type ResultadoTrajetoria,
} from '../planning/trajetoriaSegura';
import { SeguidorTrajetoria } from './seguidorTrajetoria';
import { estadoInicialQuad, type EstadoQuad } from '../physics/quadricoptero';
import { segmentoLivre } from '../planning/linhaDeVisada';
import { planejar, type OpcoesPlanejador, type Plano } from '../planning/planejador';
import type { Cenario } from '../world/cenario';
import { deEixoAngulo } from '../core/quat';
import { EZ } from '../core/vec3';
import { Missao, type Waypoint } from './missao';
import type { Simulador3D } from './simulador3d';

/**
 * Navegação autônoma da Fase 3: liga o planejador ao controlador da Fase 2.
 *
 *   cenário ──(cópia)──► mapa de crença ──► planejar() ──► waypoints ──► Missao
 *      │                                                                 │
 *      └──► sim.mundo (só para a colisão)            laço de posição ◄───┘
 *
 * Dois jeitos de seguir os waypoints:
 *   iniciarVoo       parando em cada um (a missão da Fase 2), como na Fase 3;
 *   iniciarVooSuave  trajetória minimum snap sem parar (Fase 4).
 */

/** Critério de chegada em cada waypoint: bem apertado, para não cortar a curva. */
export const MISSAO_NAVEGACAO = { raio: 0.1, velMax: 0.3, espera: 0.1 } as const;

/**
 * Waypoints com guinada: o nariz aponta para o próximo ponto (como o PX4 em
 * missões). Em trechos quase verticais mantém o rumo anterior.
 */
export function waypointsComRumo(pontos_W: readonly Vec3[], psiInicial = 0): Waypoint[] {
  let psi = psiInicial;
  return pontos_W.map((p, n) => {
    const ant = pontos_W[n - 1];
    if (ant && Math.hypot(p.x - ant.x, p.y - ant.y) > 0.05)
      psi = Math.atan2(p.y - ant.y, p.x - ant.x);
    return { pos_W: p, psi };
  });
}

/**
 * Estado inicial do drone num cenário: pousado no chão embaixo da largada, se
 * a subida vertical até ela estiver livre; senão, já pairando na largada.
 */
export function estadoInicialCenario(c: Cenario, margem: number): EstadoQuad {
  const alvo = c.mundo.centro(c.largada);
  const chao = vec3(alvo.x, alvo.y, c.mundo.origem_W.z);
  const pos = segmentoLivre(c.mundo, margem, chao, alvo, false) ? chao : alvo;
  return estadoInicialQuad(pos, deEixoAngulo(EZ, 0));
}

/**
 * Planeja no mapa de crença e entrega a missão ao simulador.
 * Devolve o plano (mesmo se falhar, para mostrar o motivo).
 */
export function iniciarVoo(
  sim: Simulador3D,
  cenario: Cenario,
  opcoes: Partial<OpcoesPlanejador> = {},
): Plano {
  // Fase 3: o drone "conhece" o mapa inteiro, então a crença é uma cópia do
  // mundo. A Fase 5 troca isto pelo mapa construído com o sensor.
  const crenca = cenario.mundo.clonar();
  const plano = planejar(crenca, cenario.largada, cenario.chegada, opcoes);
  sim.mundo = cenario.mundo;
  const margem = opcoes.margem ?? 0.15;
  sim.reiniciar(estadoInicialCenario(cenario, margem));
  if (plano.motivo !== 'ok') {
    sim.definirMissao(null);
    sim.alvo = { pos_W: sim.estado.pos_W, psi: 0 };
    return plano;
  }
  const { raio, velMax, espera } = MISSAO_NAVEGACAO;
  sim.controle.limites = { ...LIMITES_3D_PADRAO };
  sim.definirMissao(new Missao(waypointsComRumo(plano.waypoints_W), raio, velMax, espera, false));
  sim.mudarModo('posicao');
  return plano;
}

const RAD = Math.PI / 180;

/**
 * Limites do controlador para seguir uma trajetória com estes limites: um
 * pouco acima dos da trajetória, para sobrar espaço para o laço corrigir
 * erros (senão a saturação come a correção justo nas curvas).
 */
export function limitesControleParaTrajetoria(l: LimitesTrajetoria): LimitesCascata3D {
  const p = LIMITES_3D_PADRAO;
  return {
    ...p,
    velHorizontalMax: Math.max(p.velHorizontalMax, l.vMax + 1),
    velSubidaMax: Math.max(p.velSubidaMax, l.vMax + 0.5),
    velDescidaMax: Math.max(p.velDescidaMax, l.vMax + 0.5),
    acelHorizontalMax: Math.max(p.acelHorizontalMax, l.aMax + 3),
    acelSubidaMax: Math.max(p.acelSubidaMax, l.aMax + 3),
    acelDescidaMax: Math.min(G - 1, Math.max(p.acelDescidaMax, l.aMax + 1)),
    inclinacaoMax: Math.min(60 * RAD, Math.max(p.inclinacaoMax, l.inclinacaoMax + 10 * RAD)),
  };
}

export interface VooSuave {
  plano: Plano;
  /** null se o planejador falhou */
  trajetoria: ResultadoTrajetoria | null;
}

/**
 * Fase 4: planeja (A* + linha de visada, como na Fase 3), gera a trajetória
 * minimum snap pelos waypoints, corrige colisões e entrega ao simulador.
 * Tudo usando só o mapa de crença.
 */
export function iniciarVooSuave(
  sim: Simulador3D,
  cenario: Cenario,
  opcoes: Partial<OpcoesPlanejador> = {},
  opcoesTrajetoria: Partial<OpcoesTrajetoriaSegura> = {},
  feedforward = true,
): VooSuave {
  const crenca = cenario.mundo.clonar();
  const plano = planejar(crenca, cenario.largada, cenario.chegada, opcoes);
  sim.mundo = cenario.mundo;
  const margem = opcoes.margem ?? 0.15;
  const chao = opcoes.chao ?? true;
  sim.reiniciar(estadoInicialCenario(cenario, margem));
  if (plano.motivo !== 'ok') {
    sim.definirMissao(null);
    sim.definirTrajetoria(null);
    sim.alvo = { pos_W: sim.estado.pos_W, psi: 0 };
    return { plano, trajetoria: null };
  }
  const ot = { ...OPCOES_TRAJETORIA_PADRAO, ...opcoesTrajetoria };
  const pontos =
    plano.waypoints_W.length >= 2
      ? plano.waypoints_W
      : [plano.waypoints_W[0]!, plano.waypoints_W[0]!];
  const resultado = trajetoriaSegura(
    pontos,
    (a, b) => segmentoLivre(crenca, margem, a, b, chao),
    ot,
  );
  sim.controle.limites = limitesControleParaTrajetoria(ot.limites);
  sim.definirTrajetoria(new SeguidorTrajetoria(resultado.trajetoria, feedforward));
  sim.mudarModo('posicao');
  return { plano, trajetoria: resultado };
}
