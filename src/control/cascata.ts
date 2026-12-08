import { G, saturar, type EstadoPlanar, type ParametrosPlanar } from '../physics/planar';
import { misturar } from './mixer';
import { PID, type GanhosPID } from './pid';

/**
 * Controlador em cascata do drone planar:
 *
 *   posição (y, z) ──► aceleração desejada ──► (φ_ref, F) ──► ângulo ──► M ──► mixer
 *       laço externo, lento (100 Hz)                     laço interno, rápido (250 Hz)
 *
 * Os ganhos estão em unidades "normalizadas" (saem acelerações, não forças):
 * o laço de posição devolve m/s² e o de ângulo devolve rad/s². Assim eles não
 * mudam quando a massa ou a inércia mudam, e cada laço vira um sistema de 2ª
 * ordem com kp = ωn² e kd = 2·ζ·ωn.
 *
 * Para a cascata funcionar, o laço interno precisa ser bem mais rápido que o
 * externo (regra prática: ωn do ângulo ≥ 5× o da posição).
 */

export interface GanhosCascata {
  y: GanhosPID;
  z: GanhosPID;
  phi: GanhosPID;
}

export interface LimitesCascata {
  /** inclinação máxima pedida pelo laço de posição, rad */
  inclinacaoMax: number;
  /** aceleração horizontal máxima pedida, m/s² */
  acelHorizontalMax: number;
  /** aceleração vertical pedida, m/s² (para baixo, positivo; nunca pedir queda livre) */
  acelSubidaMax: number;
  acelDescidaMax: number;
  /** aceleração angular máxima pedida, rad/s² */
  alfaMax: number;
}

export const GANHOS_PADRAO: GanhosCascata = {
  // Posição: PD (ki = 0). Com o peso compensado (o termo g no empuxo), um PD
  // já não tem erro em regime se o modelo estiver certo. O integrador só é
  // necessário quando o modelo erra (massa diferente, vento) e tem um custo:
  // o zero que ele introduz causa sobressinal e uma "cauda" lenta. Experimente
  // ligar ki com carga extra para ver as duas coisas.
  y: { kp: 12, ki: 0, kd: 7 }, // ωn ≈ 3,5 rad/s, ζ ≈ 1
  z: { kp: 16, ki: 0, kd: 8 }, // ωn = 4 rad/s, ζ = 1
  // ângulo: ωn = 25 rad/s, ζ = 0,8 (≈ 6× mais rápido que a posição)
  phi: { kp: 625, ki: 0, kd: 40 },
};

export const LIMITES_PADRAO: LimitesCascata = {
  inclinacaoMax: (35 * Math.PI) / 180,
  acelHorizontalMax: 8,
  acelSubidaMax: 8,
  acelDescidaMax: 6,
  alfaMax: 2000,
};

export interface Referencia {
  y: number;
  z: number;
}

/** O que o controlador pediu no último ciclo (para a telemetria). */
export interface ComandosCascata {
  phiRef: number;
  F: number;
  M: number;
  fEsq: number;
  fDir: number;
  mixerSaturado: boolean;
}

export class ControladorCascata {
  readonly pidY: PID;
  readonly pidZ: PID;
  readonly pidPhi: PID;
  comandos: ComandosCascata = { phiRef: 0, F: 0, M: 0, fEsq: 0, fDir: 0, mixerSaturado: false };

  constructor(
    ganhos: GanhosCascata = GANHOS_PADRAO,
    public limites: LimitesCascata = LIMITES_PADRAO,
    antiWindup = true,
  ) {
    const l = limites;
    const comum = { antiWindup };
    this.pidY = new PID(
      { ...ganhos.y },
      { min: -l.acelHorizontalMax, max: l.acelHorizontalMax, limiteIntegral: 3, ...comum },
    );
    this.pidZ = new PID(
      { ...ganhos.z },
      { min: -l.acelDescidaMax, max: l.acelSubidaMax, limiteIntegral: 4, ...comum },
    );
    this.pidPhi = new PID(
      { ...ganhos.phi },
      { min: -l.alfaMax, max: l.alfaMax, limiteIntegral: 200, ...comum },
    );
  }

  set antiWindup(ligado: boolean) {
    for (const pid of [this.pidY, this.pidZ, this.pidPhi]) pid.opcoes.antiWindup = ligado;
  }

  reiniciar(): void {
    this.pidY.reiniciar();
    this.pidZ.reiniciar();
    this.pidPhi.reiniciar();
    this.comandos = { phiRef: 0, F: 0, M: 0, fEsq: 0, fDir: 0, mixerSaturado: false };
  }

  /**
   * Laço externo: erro de posição → aceleração desejada → ângulo e empuxo.
   * A referência é parada (velocidade de referência zero).
   */
  atualizarPosicao(s: EstadoPlanar, ref: Referencia, p: ParametrosPlanar, dt: number): void {
    const ay = this.pidY.atualizar(ref.y - s.y, 0 - s.vy, dt);
    const az = this.pidZ.atualizar(ref.z - s.z, 0 - s.vz, dt);

    // De m·ÿ = −F·sin φ e m·z̈ = F·cos φ − m·g, o vetor de empuxo desejado é
    // m·(ay, g + az). O ângulo que aponta o empuxo para lá:
    //   φ_ref = atan2(−ay, g + az)
    const phiRef = saturar(
      Math.atan2(-ay, G + az),
      -this.limites.inclinacaoMax,
      this.limites.inclinacaoMax,
    );
    // Empuxo: garante a componente vertical com a inclinação ATUAL do drone
    // (se ele está inclinado, precisa de mais empuxo para não cair).
    const cosPhi = Math.max(Math.cos(s.phi), 0.5);
    const F = (p.massa * (G + az)) / cosPhi;

    this.comandos.phiRef = phiRef;
    this.comandos.F = F;
  }

  /** Laço interno: erro de ângulo → aceleração angular → momento → mixer. */
  atualizarAngulo(s: EstadoPlanar, p: ParametrosPlanar, dt: number): void {
    const alfa = this.pidPhi.atualizar(this.comandos.phiRef - s.phi, 0 - s.omega, dt);
    const M = p.inercia * alfa;
    const { u, saturado } = misturar(this.comandos.F, M, p);
    this.comandos.M = M;
    this.comandos.fEsq = u.fEsq;
    this.comandos.fDir = u.fDir;
    this.comandos.mixerSaturado = saturado;
  }
}
