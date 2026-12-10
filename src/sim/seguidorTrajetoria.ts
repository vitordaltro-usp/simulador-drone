import type { ReferenciaPosicao } from '../control/cascata3d';
import { distancia, norma, soma, somaEscalada, sub, ZERO, type Vec3 } from '../core/vec3';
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
 *
 * Fase 5: `desvioAlvo_W` é um deslocamento que a camada reativa pede (fugir
 * de um obstáculo que chegou perto demais). Ele entra na posição de
 * referência filtrado (passa-baixa de 1ª ordem com constante `TAU_DESVIO`),
 * para o drone não levar um "degrau". E `comecarAgora` pula a decolagem: é o
 * que o replanejamento em voo usa, porque a trajetória nova já começa no
 * estado atual.
 */

/** maior taxa de guinada que o seguidor pede, rad/s (≈ 86°/s) */
export const TAXA_RUMO_MAX = 1.5;

/** a − b levado para (−π, π]. */
export function anguloEntre(a: number, b: number): number {
  let d = (a - b) % (2 * Math.PI);
  if (d > Math.PI) d -= 2 * Math.PI;
  if (d <= -Math.PI) d += 2 * Math.PI;
  return d;
}

/** constante de tempo do filtro do desvio reativo, s */
export const TAU_DESVIO = 0.15;

export type EtapaSeguidor = 'decolando' | 'seguindo' | 'terminou';

/** Critério para começar a trajetória depois da decolagem (igual ao da missão da Fase 3). */
const RAIO_INICIO = 0.1;
const VEL_INICIO = 0.3;
/**
 * Fase 7: se depois deste tempo decolando o drone ainda não chegou a
 * `RAIO_INICIO` do começo (massa muito diferente da nominal ou vento forte
 * deixam um erro que o integrador limitado não apaga), começa assim mesmo,
 * desde que esteja quase parado. Antes ele ficava pairando para sempre.
 */
export const TEMPO_DECOLAGEM_MAX = 6;

export class SeguidorTrajetoria {
  etapa: EtapaSeguidor = 'decolando';
  /** instante (tempo do simulador) em que a trajetória começou */
  t0 = 0;
  /** tempo dentro da trajetória, s */
  tTraj = 0;
  private psi: number;
  referencia: ReferenciaPosicao;
  /** desvio pedido pela camada reativa (Fase 5), m */
  desvioAlvo_W: Vec3 = ZERO;
  /** desvio aplicado agora (filtrado), m */
  desvio_W: Vec3 = ZERO;
  private tAnterior: number | null = null;
  /** instante da primeira atualização (início da decolagem) */
  private tDecolagem: number | null = null;
  /** true se a trajetória começou pelo tempo limite, longe do ponto inicial */
  comecouPorTempo = false;

  constructor(
    readonly trajetoria: TrajetoriaPolinomial,
    /**
     * Passar velocidade, aceleração e jerk ao controlador (feedforward).
     * Desligado, ele só recebe a posição e corre atrás do erro (para comparar).
     */
    public feedforward = true,
    /** abaixo desta velocidade horizontal o rumo não muda, m/s */
    readonly velRumo = 0.3,
    /** rumo inicial; padrão: o da primeira direção da trajetória */
    psiInicial?: number,
    /** maior taxa de guinada pedida, rad/s */
    readonly taxaRumoMax = TAXA_RUMO_MAX,
  ) {
    this.psi = psiInicial ?? rumoInicial(trajetoria);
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
    this.desvioAlvo_W = ZERO;
    this.desvio_W = ZERO;
    this.tAnterior = null;
    this.tDecolagem = null;
    this.comecouPorTempo = false;
  }

  /** Começa a trajetória já, sem decolar até o início (replanejamento em voo). */
  comecarAgora(tempo: number): void {
    this.etapa = 'seguindo';
    this.t0 = tempo;
    this.tTraj = 0;
  }

  /** Guinada atual da referência, rad. */
  get rumo(): number {
    return this.psi;
  }

  /** Filtra o desvio e soma na posição da referência. */
  private comDesvio(ref: ReferenciaPosicao, dt: number): ReferenciaPosicao {
    const k = Math.min(1, dt / TAU_DESVIO);
    this.desvio_W = somaEscalada(this.desvio_W, sub(this.desvioAlvo_W, this.desvio_W), k);
    if (norma(this.desvio_W) < 1e-6) return ref;
    return { ...ref, pos_W: soma(ref.pos_W, this.desvio_W) };
  }

  /** Chamado pelo simulador no ritmo do laço de posição. */
  atualizar(tempo: number, pos_W: Vec3, vel_W: Vec3): ReferenciaPosicao {
    const dt = this.tAnterior === null ? 0 : Math.max(0, tempo - this.tAnterior);
    this.tAnterior = tempo;
    this.referencia = this.comDesvio(this.semDesvio(tempo, pos_W, vel_W, dt), dt);
    return this.referencia;
  }

  /** A referência da trajetória pura (Fase 4). */
  private semDesvio(tempo: number, pos_W: Vec3, vel_W: Vec3, dt: number): ReferenciaPosicao {
    const traj = this.trajetoria;
    if (this.etapa === 'decolando') {
      const inicio = traj.derivada(0, 0);
      this.tDecolagem ??= tempo;
      const parado = norma(vel_W) < VEL_INICIO;
      const perto = distancia(pos_W, inicio) < RAIO_INICIO;
      const esgotou = tempo - this.tDecolagem >= TEMPO_DECOLAGEM_MAX;
      if (parado && (perto || esgotou)) {
        this.etapa = 'seguindo';
        this.t0 = tempo;
        this.comecouPorTempo = !perto;
      } else {
        return { pos_W: inicio, psi: this.psi };
      }
    }

    this.tTraj = Math.min(tempo - this.t0, traj.duracao);
    if (this.etapa === 'seguindo' && this.tTraj >= traj.duracao) this.etapa = 'terminou';
    const p = traj.amostrar(this.tTraj);
    if (this.etapa === 'terminou') {
      return { pos_W: p.pos_W, psi: this.psi };
    }

    const v2 = p.vel_W.x * p.vel_W.x + p.vel_W.y * p.vel_W.y;
    let psiPonto = 0;
    if (v2 > this.velRumo * this.velRumo) {
      const alvo = Math.atan2(p.vel_W.y, p.vel_W.x);
      const desejado = (p.vel_W.x * p.acel_W.y - p.vel_W.y * p.acel_W.x) / v2;
      // Fase 5: a trajetória pode dar ré (replanejamento) e o rumo pularia
      // 180° de uma vez. Um erro de guinada tão grande atrapalha o controle
      // da inclinação (o erro de atitude por quatérnio mistura os eixos), e o
      // drone sai da trajetória. Então o rumo anda no máximo `taxaRumoMax`.
      const erro = anguloEntre(alvo, this.psi);
      const passo = this.taxaRumoMax * dt;
      if (Math.abs(erro) <= passo) {
        this.psi = alvo;
        psiPonto = Math.max(-this.taxaRumoMax, Math.min(this.taxaRumoMax, desejado));
      } else {
        this.psi = anguloEntre(this.psi + Math.sign(erro) * passo, 0);
        psiPonto = Math.sign(erro) * this.taxaRumoMax;
      }
    }
    return this.feedforward ? { ...p, psi: this.psi, psiPonto } : { pos_W: p.pos_W, psi: this.psi };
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
