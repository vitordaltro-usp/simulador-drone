import { vec3, type Vec3 } from '../core/vec3';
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
 * O drone segue os waypoints parando em cada um (a missão da Fase 2). A
 * trajetória suave, sem parar, é a Fase 4.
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
  sim.definirMissao(new Missao(waypointsComRumo(plano.waypoints_W), raio, velMax, espera, false));
  sim.mudarModo('posicao');
  return plano;
}
