import { escala, somaEscalada, sub, vec3, ZERO, type Vec3 } from '../core/vec3';
import type { TipoAgente } from '../world/agentes';
import type { Deteccao } from './sensorAlcance';

/**
 * Rastreador de obstáculos com filtro α-β (Fase 5).
 *
 * Para prever onde um obstáculo vai estar, precisamos da velocidade dele, e
 * o sensor só mede a posição. O filtro α-β é a versão mais simples de um
 * filtro de Kalman de velocidade constante, com ganhos fixos:
 *
 *   previsão:   p̂⁻ = p̂ + v̂·Δt          (anda em linha reta desde a última medida)
 *   resíduo:    r  = medida − p̂⁻
 *   correção:   p̂  = p̂⁻ + α·r
 *               v̂  = v̂  + (β/Δt)·r
 *
 * α perto de 1 confia na medida; β pequeno deixa a velocidade mais lisa
 * (menos sensível a ruído) mas mais lenta para perceber uma curva. Sem ruído,
 * α = β = 1 daria a diferença finita pura. Com α = 0,7 e β = 0,4 a
 * estimativa acompanha uma mudança de direção em ~0,2 s (4 leituras a 20 Hz).
 *
 * Previsão do movimento (o que o escopo pede): velocidade constante,
 *   p(t) = p̂ + v̂·(t − t_medida).
 *
 * Quando um obstáculo some do sensor (atrás de uma parede, fora do alcance),
 * a trilha continua sendo prevista por `tempoMemoria` segundos e depois é
 * apagada.
 */

export interface ObstaculoRastreado {
  id: number;
  tipo: TipoAgente;
  /** posição estimada no instante `tempo`, m */
  pos_W: Vec3;
  /** velocidade estimada, m/s */
  vel_W: Vec3;
  /** instante da última medida, s */
  tempo: number;
  /** quantas medidas já recebeu (com 1, a velocidade ainda é desconhecida) */
  medidas: number;
}

export interface ConfigRastreador {
  alfa: number;
  beta: number;
  /** quanto tempo manter uma trilha sem medida, s */
  tempoMemoria: number;
}

export const RASTREADOR_PADRAO: ConfigRastreador = { alfa: 0.7, beta: 0.4, tempoMemoria: 1 };

/** Posição prevista no instante t (velocidade constante). */
export function preverPosicao(o: ObstaculoRastreado, t: number): Vec3 {
  return somaEscalada(o.pos_W, o.vel_W, t - o.tempo);
}

export class Rastreador {
  readonly trilhas = new Map<number, ObstaculoRastreado>();

  constructor(public config: ConfigRastreador = { ...RASTREADOR_PADRAO }) {}

  limpar(): void {
    this.trilhas.clear();
  }

  /** Incorpora as detecções de uma leitura e apaga as trilhas velhas. */
  atualizar(deteccoes: readonly Deteccao[], tempo: number): void {
    const { alfa, beta, tempoMemoria } = this.config;
    for (const d of deteccoes) {
      const o = this.trilhas.get(d.id);
      if (!o) {
        this.trilhas.set(d.id, {
          id: d.id,
          tipo: d.tipo,
          pos_W: d.pos_W,
          vel_W: ZERO,
          tempo: d.tempo,
          medidas: 1,
        });
        continue;
      }
      const dt = d.tempo - o.tempo;
      if (dt <= 0) continue;
      if (o.medidas === 1) {
        // Segunda medida: a velocidade é a diferença finita (não há nada para filtrar).
        o.vel_W = escala(sub(d.pos_W, o.pos_W), 1 / dt);
        o.pos_W = d.pos_W;
      } else {
        const previsto = preverPosicao(o, d.tempo);
        const r = sub(d.pos_W, previsto);
        o.pos_W = somaEscalada(previsto, r, alfa);
        o.vel_W = somaEscalada(o.vel_W, r, beta / dt);
      }
      // Pessoas andam no chão: velocidade vertical é zero por definição.
      if (o.tipo === 'pessoa') o.vel_W = vec3(o.vel_W.x, o.vel_W.y, 0);
      o.tempo = d.tempo;
      o.medidas++;
    }
    for (const [id, o] of this.trilhas) {
      if (tempo - o.tempo > tempoMemoria) this.trilhas.delete(id);
    }
  }

  get lista(): ObstaculoRastreado[] {
    return [...this.trilhas.values()];
  }
}
