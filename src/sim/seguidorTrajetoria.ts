import type { ReferenciaPosicao } from '../control/cascata3d';
import { distancia, norma, type Vec3 } from '../core/vec3';
import type { TrajetoriaPolinomial } from '../planning/trajetoria';

/**
 * Seguidor de trajetória da Fase 4: transforma a trajetória polinomial numa
 * referência completa para o laço de posição (posição + velocidade +
 * aceleração + jerk + guinada), a cada ciclo de 100 Hz.
 *
 * Três etapas:
 *   decolando  vai (parando) até o começo da trajetória, com o nariz já
 *              apontado para a primeira direção do voo;
 *   seguindo   t_traj = tempo − t₀, amostra o polinômio;
 *   terminou   fica pairando no último ponto.
 *
 * Guinada: o nariz acompanha a velocidade horizontal (estilo FPV). Abaixo de
 * `velRumo` o rumo fica parado, para não girar à toa quando quase parado.
 * Com ψ = atan2(v_y, v_x):  ψ̇ = (v_x·a_y − v_y·a_x) / (v_x² + v_y²).
 */

export type EtapaSeguidor = 'decolando' | 'seguindo' | 'terminou';

/** Critério para começar a trajetória depois da decolagem (igual ao da missão da Fase 3). */
const RAIO_INICIO = 0.1;
const VEL_INICIO = 0.3;

export class SeguidorTrajetoria {
  etapa: EtapaSeguidor = 'decolando';
  /** instante (tempo do simulador) em que a trajetória começou */
  t0 = 0;
  /** tempo dentro da trajetória, s */
  tTraj = 0;
  private psi: number;
  referencia: ReferenciaPosicao;

  constructor(
    readonly trajetoria: TrajetoriaPolinomial,
    /**
     * Passar velocidade, aceleração e jerk ao controlador (feedforward).
     * Desligado, ele só recebe a posição e corre atrás do erro (para comparar).
     */
    public feedforward = true,
    /** abaixo desta velocidade horizontal o rumo não muda, m/s */
    readonly velRumo = 0.3,
  ) {
    this.psi = rumoInicial(trajetoria);
    this.referencia = { pos_W: trajetoria.derivada(0, 0), psi: this.psi };
  }

  get terminou(): boolean {
    return this.etapa === 'terminou';
  }

  reiniciar(): void {
    this.etapa = 'decolando';
    this.t0 = 0;
    this.tTraj = 0;
    this.psi = rumoInicial(this.trajetoria);
    this.referencia = { pos_W: this.trajetoria.derivada(0, 0), psi: this.psi };
  }

  /** Chamado pelo simulador no ritmo do laço de posição. */
  atualizar(tempo: number, pos_W: Vec3, vel_W: Vec3): ReferenciaPosicao {
    const traj = this.trajetoria;
    if (this.etapa === 'decolando') {
      const inicio = traj.derivada(0, 0);
      if (distancia(pos_W, inicio) < RAIO_INICIO && norma(vel_W) < VEL_INICIO) {
        this.etapa = 'seguindo';
        this.t0 = tempo;
      } else {
        this.referencia = { pos_W: inicio, psi: this.psi };
        return this.referencia;
      }
    }

    this.tTraj = Math.min(tempo - this.t0, traj.duracao);
    if (this.etapa === 'seguindo' && this.tTraj >= traj.duracao) this.etapa = 'terminou';
    const p = traj.amostrar(this.tTraj);
    if (this.etapa === 'terminou') {
      this.referencia = { pos_W: p.pos_W, psi: this.psi };
      return this.referencia;
    }

    const v2 = p.vel_W.x * p.vel_W.x + p.vel_W.y * p.vel_W.y;
    let psiPonto = 0;
    if (v2 > this.velRumo * this.velRumo) {
      this.psi = Math.atan2(p.vel_W.y, p.vel_W.x);
      psiPonto = (p.vel_W.x * p.acel_W.y - p.vel_W.y * p.acel_W.x) / v2;
    }
    this.referencia = this.feedforward
      ? { ...p, psi: this.psi, psiPonto }
      : { pos_W: p.pos_W, psi: this.psi };
    return this.referencia;
  }
}

/** Rumo da primeira direção horizontal da trajetória (0 se ela só sobe/desce). */
export function rumoInicial(traj: TrajetoriaPolinomial): number {
  const w = traj.waypoints_W;
  const a = w[0]!;
  for (const b of w.slice(1)) {
    if (Math.hypot(b.x - a.x, b.y - a.y) > 0.05) return Math.atan2(b.y - a.y, b.x - a.x);
  }
  return 0;
}
