import { conj, deColunas, girar, mul, vetorial, type Quat } from '../core/quat';
import {
  cross,
  dot,
  escala,
  EX,
  EY,
  EZ,
  hadamard,
  limitarNorma,
  norma,
  normalizar,
  saturarComp,
  soma,
  sub,
  vec3,
  ZERO,
  type Vec3,
} from '../core/vec3';
import {
  empuxoMaxMotor,
  G,
  omegaParaEmpuxo,
  type EstadoQuad,
  type ParametrosQuad,
  type Quatro,
} from '../physics/quadricoptero';
import { misturarX } from './mixerX';
import { PID, type GanhosPID } from './pid';

/**
 * Controle em cascata do quadricóptero 3D, com a mesma estrutura do PX4:
 *
 *  posição ─P─► velocidade ─PID─► aceleração ─► (atitude, empuxo) ─P─► taxa ─PID─► torque ─► mixer
 *   100 Hz                                          250 Hz            500 Hz
 *
 * Cada laço devolve uma grandeza "normalizada" (m/s, m/s², rad/s, rad/s²),
 * como na Fase 1: os ganhos não mudam se a massa ou a inércia mudarem.
 * Os modos manuais entram no meio da cascata:
 *   - "ângulo" (angle): o piloto dá a atitude e o empuxo; pula a posição;
 *   - "acro":           o piloto dá a taxa angular e o empuxo; pula a atitude.
 * Derivação e escolha dos ganhos em docs/fase2-modelo.md, seção 4.
 */

export interface GanhosPorEixo {
  x: GanhosPID;
  y: GanhosPID;
  z: GanhosPID;
}

export interface GanhosCascata3D {
  /** posição → velocidade, 1/s (só proporcional) */
  posicao: Vec3;
  /** velocidade → aceleração, por eixo do mundo */
  velocidade: GanhosPorEixo;
  /** erro de atitude → taxa angular, 1/s, por eixo do corpo */
  atitude: Vec3;
  /** taxa angular → aceleração angular, por eixo do corpo */
  taxa: GanhosPorEixo;
}

export interface LimitesCascata3D {
  velHorizontalMax: number;
  velSubidaMax: number;
  velDescidaMax: number;
  acelHorizontalMax: number;
  acelSubidaMax: number;
  /** aceleração para baixo, positiva; menor que g para nunca pedir queda livre */
  acelDescidaMax: number;
  /** inclinação máxima (ângulo entre z do corpo e a vertical), rad */
  inclinacaoMax: number;
  /** taxa angular máxima pedida pelo laço de atitude, rad/s */
  taxaMax: Vec3;
}

export const GANHOS_3D_PADRAO: GanhosCascata3D = {
  posicao: vec3(1.2, 1.2, 1.5),
  // ki > 0 aqui, ao contrário da Fase 1: com estes ganhos mais baixos, 20% de
  // carga extra deixaria o drone 0,33 m abaixo do alvo (ver fase2-modelo.md).
  velocidade: {
    x: { kp: 3, ki: 1, kd: 0 },
    y: { kp: 3, ki: 1, kd: 0 },
    z: { kp: 4, ki: 2, kd: 0 },
  },
  atitude: vec3(8, 8, 3),
  taxa: {
    x: { kp: 40, ki: 0, kd: 0.6 },
    y: { kp: 40, ki: 0, kd: 0.6 },
    z: { kp: 20, ki: 0, kd: 0 },
  },
};

const RAD = Math.PI / 180;

export const LIMITES_3D_PADRAO: LimitesCascata3D = {
  velHorizontalMax: 2,
  velSubidaMax: 1.5,
  velDescidaMax: 1,
  acelHorizontalMax: 6,
  acelSubidaMax: 6,
  acelDescidaMax: 5,
  inclinacaoMax: 35 * RAD,
  taxaMax: vec3(400 * RAD, 400 * RAD, 200 * RAD),
};

/** Referência para o laço de posição. Velocidade e aceleração são "feedforward" opcional. */
export interface ReferenciaPosicao {
  pos_W: Vec3;
  vel_W?: Vec3;
  acel_W?: Vec3;
  /** jerk da trajetória (Fase 4): vira feedforward de taxa angular */
  jerk_W?: Vec3;
  /** guinada desejada, rad */
  psi: number;
  /** derivada da guinada desejada, rad/s (feedforward de r) */
  psiPonto?: number;
}

/** O que cada laço pediu no último ciclo (telemetria). */
export interface ComandosCascata3D {
  velRef_W: Vec3;
  acelRef_W: Vec3;
  qRef_WB: Quat;
  omegaRef_B: Vec3;
  /** parte de omegaRef_B que veio da trajetória (planicidade diferencial), rad/s */
  omegaFF_B: Vec3;
  alfaRef_B: Vec3;
  /** empuxo total pedido, N */
  T: number;
  tau_B: Vec3;
  /** empuxo pedido a cada motor depois do mixer, N */
  f: Quatro;
  /** velocidade pedida a cada motor, rad/s */
  omegaCmd: Quatro;
  mixerSaturado: boolean;
}

function comandosZerados(): ComandosCascata3D {
  return {
    velRef_W: ZERO,
    acelRef_W: ZERO,
    qRef_WB: { w: 1, x: 0, y: 0, z: 0 },
    omegaRef_B: ZERO,
    omegaFF_B: ZERO,
    alfaRef_B: ZERO,
    T: 0,
    tau_B: ZERO,
    f: [0, 0, 0, 0],
    omegaCmd: [0, 0, 0, 0],
    mixerSaturado: false,
  };
}

function trioPID(g: GanhosPorEixo, lim: Vec3, limI: Vec3): [PID, PID, PID] {
  const mk = (k: GanhosPID, l: number, li: number) =>
    new PID({ ...k }, { min: -l, max: l, limiteIntegral: li, antiWindup: true });
  return [mk(g.x, lim.x, limI.x), mk(g.y, lim.y, limI.y), mk(g.z, lim.z, limI.z)];
}

/**
 * Atitude desejada a partir da direção do empuxo e da guinada (Mellinger &
 * Kumar 2011; Lee et al. 2010): o eixo z do corpo aponta para o empuxo
 * desejado, e o eixo x fica o mais perto possível do rumo ψ.
 */
export function atitudeDeEmpuxo(b3: Vec3, psi: number): Quat {
  const rumo = vec3(Math.cos(psi), Math.sin(psi), 0);
  // b2 ⟂ b3 e ⟂ rumo; se b3 estiver deitado na direção do rumo, usa o eixo y como reserva.
  const b2 = normalizar(cross(b3, rumo), vec3(-Math.sin(psi), Math.cos(psi), 0));
  const b1 = cross(b2, b3);
  return deColunas(b1, b2, b3);
}

/**
 * Erro de atitude como vetor no CORPO, pronto para virar taxa angular:
 *   q_e = q* ⊗ q_ref        (rotação que falta, vista do corpo)
 *   e   = 2 · sinal(w_e) · vetorial(q_e)
 * Para erros pequenos, e ≈ ângulo · eixo. Para erros grandes ele satura
 * suavemente (2·sin(ângulo/2)), e o sinal escolhe o caminho mais curto.
 */
export function erroAtitude(q_WB: Quat, qRef_WB: Quat): Vec3 {
  const qe = mul(conj(q_WB), qRef_WB);
  return escala(vetorial(qe), qe.w < 0 ? -2 : 2);
}

/**
 * Feedforward de taxa angular por planicidade diferencial (Mellinger & Kumar
 * 2011, seção III): a taxa que o corpo precisa ter para seguir o jerk da
 * trajetória sem esperar o erro de atitude aparecer.
 *
 * O empuxo por massa é a_T·b₃ = a + g·ẑ. Derivando no tempo:
 *     j = ȧ_T·b₃ + a_T·(ω × b₃)
 * A parte de j perpendicular a b₃ só pode vir da rotação do corpo:
 *     h_ω = (j − (b₃·j)·b₃) / a_T = ω × b₃
 * e, escrevendo ω = p·b₁ + q·b₂ + r·b₃, temos ω × b₃ = q·b₁ − p·b₂, logo
 *     p = −h_ω·b₂      q = h_ω·b₁
 * A guinada entra só no eixo r: r = ψ̇·(ẑ·b₃).
 *
 * @param qRef_WB  atitude desejada (dá b₁, b₂, b₃)
 * @param aT       empuxo por massa desejado, m/s²
 */
export function taxaDePlanicidade(
  qRef_WB: Quat,
  aT: number,
  jerk_W: Vec3 | undefined,
  psiPonto = 0,
): Vec3 {
  const b1 = girar(qRef_WB, EX);
  const b2 = girar(qRef_WB, EY);
  const b3 = girar(qRef_WB, EZ);
  const r = psiPonto * b3.z;
  if (!jerk_W || aT < 1e-6) return vec3(0, 0, r);
  const hw = escala(sub(jerk_W, escala(b3, dot(b3, jerk_W))), 1 / aT);
  return vec3(-dot(hw, b2), dot(hw, b1), r);
}

/** Aceleração necessária para vencer o arrasto linear do corpo a uma velocidade `vel_W`. */
export function aceleracaoArrasto(q_WB: Quat, vel_W: Vec3, p: ParametrosQuad): Vec3 {
  const v_B = girar(conj(q_WB), vel_W);
  return escala(girar(q_WB, hadamard(p.arrasto, v_B)), 1 / p.massa);
}

export class ControladorQuad {
  readonly pidVel: [PID, PID, PID];
  readonly pidTaxa: [PID, PID, PID];
  ganhosPosicao: Vec3;
  ganhosAtitude: Vec3;
  comandos: ComandosCascata3D = comandosZerados();
  private omegaAnterior_B: Vec3 = ZERO;

  constructor(
    ganhos: GanhosCascata3D = GANHOS_3D_PADRAO,
    public limites: LimitesCascata3D = { ...LIMITES_3D_PADRAO },
  ) {
    this.ganhosPosicao = ganhos.posicao;
    this.ganhosAtitude = ganhos.atitude;
    const aH = limites.acelHorizontalMax;
    this.pidVel = trioPID(
      ganhos.velocidade,
      vec3(aH, aH, Math.max(limites.acelSubidaMax, limites.acelDescidaMax)),
      vec3(2, 2, 3),
    );
    this.pidTaxa = trioPID(ganhos.taxa, vec3(3000, 3000, 800), vec3(300, 300, 100));
  }

  reiniciar(): void {
    for (const pid of [...this.pidVel, ...this.pidTaxa]) pid.reiniciar();
    this.comandos = comandosZerados();
    this.omegaAnterior_B = ZERO;
  }

  /**
   * Laço de posição (externo): erro de posição → velocidade → aceleração →
   * atitude e empuxo desejados.
   */
  atualizarPosicao(s: EstadoQuad, ref: ReferenciaPosicao, p: ParametrosQuad, dt: number): void {
    const l = this.limites;

    // P na posição → velocidade desejada (limitada), mais o feedforward.
    const erroPos = sub(ref.pos_W, s.pos_W);
    let velRef = soma(hadamard(this.ganhosPosicao, erroPos), ref.vel_W ?? ZERO);
    const h = limitarNorma(vec3(velRef.x, velRef.y, 0), l.velHorizontalMax);
    velRef = vec3(h.x, h.y, Math.min(l.velSubidaMax, Math.max(-l.velDescidaMax, velRef.z)));

    // PID na velocidade → aceleração desejada (D da medida desligado: kd = 0).
    const erroVel = sub(velRef, s.vel_W);
    const [px, py, pz] = this.pidVel;
    let acel = vec3(
      px.atualizar(erroVel.x, 0, dt),
      py.atualizar(erroVel.y, 0, dt),
      pz.atualizar(erroVel.z, 0, dt),
    );
    acel = soma(acel, ref.acel_W ?? ZERO);
    // Fase 4: compensa o arrasto que a velocidade da trajetória vai causar
    // (modelo nominal D_B = −c ⊙ v_B). Sem isto o drone fica sempre um pouco
    // atrás da referência, esperando o integrador "descobrir" o arrasto.
    if (ref.vel_W) acel = soma(acel, aceleracaoArrasto(s.q_WB, ref.vel_W, p));
    const aH = limitarNorma(vec3(acel.x, acel.y, 0), l.acelHorizontalMax);
    acel = vec3(aH.x, aH.y, Math.min(l.acelSubidaMax, Math.max(-l.acelDescidaMax, acel.z)));

    // Força desejada: m·(a + g·ẑ). A componente vertical é sempre positiva
    // (acelDescidaMax < g), então o drone nunca é mandado de cabeça para baixo.
    let F = escala(soma(acel, vec3(0, 0, G)), p.massa);
    // Limite de inclinação: componente horizontal ≤ vertical · tan(inclinação máx.).
    const hMax = F.z * Math.tan(l.inclinacaoMax);
    const Fh = limitarNorma(vec3(F.x, F.y, 0), hMax);
    F = vec3(Fh.x, Fh.y, F.z);

    const b3Ref = normalizar(F);
    const qRef = atitudeDeEmpuxo(b3Ref, ref.psi);
    this.comandos.qRef_WB = qRef;
    this.comandos.omegaFF_B = taxaDePlanicidade(qRef, norma(F) / p.massa, ref.jerk_W, ref.psiPonto);
    // Empuxo: projeção de F no eixo z ATUAL do corpo (se ainda não inclinou
    // o bastante, não adianta empurrar na direção errada).
    const b3 = girar(s.q_WB, EZ);
    this.comandos.T = Math.max(0, dot(F, b3));
    this.comandos.velRef_W = velRef;
    this.comandos.acelRef_W = acel;
  }

  /** Modo ângulo/manual: o piloto define a atitude e o empuxo diretamente. */
  definirAtitude(qRef_WB: Quat, T: number): void {
    this.comandos.qRef_WB = qRef_WB;
    this.comandos.omegaFF_B = ZERO;
    this.comandos.T = T;
  }

  /**
   * Laço de atitude: erro por quatérnio (D4) → taxa angular desejada no corpo,
   * mais o feedforward de taxa da trajetória (zero fora da Fase 4).
   */
  atualizarAtitude(s: EstadoQuad): void {
    const e = erroAtitude(s.q_WB, this.comandos.qRef_WB);
    const omega = soma(hadamard(this.ganhosAtitude, e), this.comandos.omegaFF_B);
    this.comandos.omegaRef_B = saturarComp(omega, this.limites.taxaMax);
  }

  /** Modo acro: o piloto define a taxa angular e o empuxo diretamente. */
  definirTaxa(omegaRef_B: Vec3, T: number): void {
    this.comandos.omegaRef_B = omegaRef_B;
    this.comandos.T = T;
  }

  /**
   * Laço de taxa angular (o mais interno) e mixer:
   *   α = PID(ω_ref − ω)              (D sobre a medida: −kd · ω̇)
   *   τ = J·α + ω × (J·ω)            (cancela o termo giroscópico)
   */
  atualizarTaxa(s: EstadoQuad, p: ParametrosQuad, dt: number): void {
    const erro = sub(this.comandos.omegaRef_B, s.omega_B);
    const derivadaMedida = escala(sub(s.omega_B, this.omegaAnterior_B), 1 / dt);
    this.omegaAnterior_B = s.omega_B;
    const [px, py, pz] = this.pidTaxa;
    const alfa = vec3(
      px.atualizar(erro.x, -derivadaMedida.x, dt),
      py.atualizar(erro.y, -derivadaMedida.y, dt),
      pz.atualizar(erro.z, -derivadaMedida.z, dt),
    );
    const Jw = hadamard(p.inercia, s.omega_B);
    const tau = soma(hadamard(p.inercia, alfa), cross(s.omega_B, Jw));

    const fMax = empuxoMaxMotor(p);
    const mix = misturarX(this.comandos.T, tau, p.braco, p.kappa, fMax);
    this.comandos.alfaRef_B = alfa;
    this.comandos.tau_B = tau;
    this.comandos.f = mix.f;
    this.comandos.mixerSaturado = mix.saturado;
    this.comandos.omegaCmd = mix.f.map((fi) => omegaParaEmpuxo(fi, p)) as Quatro;
  }

  /** Desliga os motores (desarmado). */
  desarmar(): void {
    this.comandos.T = 0;
    this.comandos.f = [0, 0, 0, 0];
    this.comandos.omegaCmd = [0, 0, 0, 0];
  }
}
