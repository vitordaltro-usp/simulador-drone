import {
  conj,
  derivadaQ,
  exp,
  girar,
  girarInverso,
  mul,
  normalizarQ,
  quat,
  IDENTIDADE,
  type Quat,
} from '../core/quat';
import {
  cross,
  divComp,
  hadamard,
  escala,
  soma,
  somaEscalada,
  sub,
  vec3,
  ZERO,
  type Vec3,
} from '../core/vec3';
import { passoRK4 } from './integradores';
import type { NomeIntegrador } from './integradores';

/**
 * Quadricóptero 6-DOF (Fase 2). Derivação completa em docs/fase2-modelo.md.
 *
 * Estado: posição e velocidade no mundo (ENU), atitude q_WB (corpo FLU →
 * mundo), velocidade angular no corpo e a velocidade de cada motor.
 *
 * Equações (Newton-Euler + modelo dos motores):
 *
 *   ṗ_W = v_W
 *   v̇_W = g_W + ( R_WB · (T_B + D_B) + F_ext_W ) / m
 *   q̇   = ½ · q ⊗ (0, ω_B)
 *   ω̇_B = J⁻¹ · ( τ_B − ω_B × (J · ω_B) )
 *   Ω̇_i = ( Ω_cmd,i − Ω_i ) / τ_m                  (motor: atraso de 1ª ordem)
 *
 *   f_i = k_F · Ω_i²                    empuxo de cada hélice, em +z_B
 *   T_B = (0, 0, Σ f_i)
 *   τ_B = Σ r_i × (0, 0, f_i)  +  Σ (0, 0, −s_i · κ · f_i)
 *   D_B = −c ⊙ (v_B − vento_B)          arrasto linear do corpo
 *
 * s_i = +1 para hélice CCW (vista de cima), −1 para CW: o torque de reação
 * sobre o corpo é oposto ao giro da hélice (docs/convencoes.md).
 */

export const G = 9.81; // m/s²
export const GRAVIDADE_W: Vec3 = vec3(0, 0, -G);

/** Um motor do X: posição no corpo e sentido de giro (+1 CCW, −1 CW). */
export interface Motor {
  readonly posicao_B: Vec3;
  readonly sentido: 1 | -1;
}

/**
 * Geometria do Quad X no padrão PX4 (ADR-003), índices 0–3 = M1–M4:
 *   M1 frente-direita CCW · M2 trás-esquerda CCW · M3 frente-esquerda CW · M4 trás-direita CW
 */
export function geometriaX(braco: number): readonly Motor[] {
  const d = braco / Math.SQRT2;
  return [
    { posicao_B: vec3(d, -d, 0), sentido: 1 },
    { posicao_B: vec3(-d, d, 0), sentido: 1 },
    { posicao_B: vec3(d, d, 0), sentido: -1 },
    { posicao_B: vec3(-d, -d, 0), sentido: -1 },
  ];
}

export interface ParametrosQuad {
  /** massa, kg */
  massa: number;
  /** momentos principais de inércia (Ixx, Iyy, Izz), kg·m² — J diagonal */
  inercia: Vec3;
  /** distância do centro ao eixo de cada motor, m */
  braco: number;
  /** coeficiente de empuxo: f = kF · Ω², N/(rad/s)² */
  kF: number;
  /** razão torque de arrasto da hélice / empuxo: τ = κ · f, m */
  kappa: number;
  /** velocidade máxima do motor, rad/s */
  omegaMax: number;
  /** constante de tempo do motor (atraso de 1ª ordem), s */
  tauMotor: number;
  /** coeficientes de arrasto linear do corpo, por eixo do corpo, N/(m/s) */
  arrasto: Vec3;
}

/**
 * Preset "Crazyflie 2.0" (D1, ADR-007). Origem de cada número em
 * docs/fase2-modelo.md, seção 2:
 *   - massa, inércia, κ: Förster (2015), identificação de sistema na ETH;
 *   - Ω_max e kF: ajustados para o empuxo máximo de 0,148 N por motor que a
 *     Fase 1 já usava (curva PWM → rpm → empuxo de Förster);
 *   - τ_m e arrasto: estimativas de ordem de grandeza, a validar.
 */
export const OMEGA_MAX_CF = 6545; // rad/s ≈ 62 500 rpm
export const EMPUXO_MAX_MOTOR_CF = 0.148; // N

export const CRAZYFLIE_3D: ParametrosQuad = {
  massa: 0.027,
  inercia: vec3(1.395e-5, 1.436e-5, 2.173e-5),
  braco: 0.046,
  kF: EMPUXO_MAX_MOTOR_CF / (OMEGA_MAX_CF * OMEGA_MAX_CF),
  kappa: 0.005964552,
  omegaMax: OMEGA_MAX_CF,
  tauMotor: 0.02,
  arrasto: vec3(0.015, 0.015, 0.017),
};

export const empuxoMaxMotor = (p: ParametrosQuad): number => p.kF * p.omegaMax * p.omegaMax;

/** Velocidade de motor (rad/s) que produz o empuxo `f` em regime. */
export const omegaParaEmpuxo = (f: number, p: ParametrosQuad): number =>
  Math.sqrt(Math.max(f, 0) / p.kF);

export type Quatro = [number, number, number, number];

export interface EstadoQuad {
  pos_W: Vec3;
  vel_W: Vec3;
  q_WB: Quat;
  omega_B: Vec3;
  /** velocidade de cada motor M1–M4, rad/s */
  motores: Quatro;
}

/** O que vem de fora do drone durante um passo (fica constante no passo). */
export interface EntradaQuad {
  /** velocidade pedida a cada motor (o "ESC"), rad/s; a física satura em [0, Ω_max] */
  omegaCmd: Quatro;
  /** força externa no mundo (empurrão), N */
  forcaExterna_W?: Vec3;
  /** velocidade do vento no mundo, m/s */
  vento_W?: Vec3;
}

export function estadoInicialQuad(pos_W: Vec3 = ZERO, q_WB: Quat = IDENTIDADE): EstadoQuad {
  return { pos_W, vel_W: ZERO, q_WB, omega_B: ZERO, motores: [0, 0, 0, 0] };
}

/** Estado de hover: parado, nivelado e com os motores girando no empuxo m·g/4. */
export function estadoHover(pos_W: Vec3, p: ParametrosQuad): EstadoQuad {
  const w = omegaParaEmpuxo((p.massa * G) / 4, p);
  return { ...estadoInicialQuad(pos_W), motores: [w, w, w, w] };
}

/** Empuxo de cada motor a partir da velocidade, N. */
export const empuxos = (motores: Quatro, p: ParametrosQuad): Quatro =>
  motores.map((w) => p.kF * w * w) as Quatro;

/**
 * Empuxo total (em +z_B) e torque no corpo produzidos pelos empuxos `f`.
 * Escrito como soma sobre os motores para ficar igual à física:
 * braço × força, mais o torque de reação de cada hélice.
 */
export function empuxoETorque(f: Quatro, p: ParametrosQuad): { T: number; tau_B: Vec3 } {
  let T = 0;
  let tau_B = ZERO;
  geometriaX(p.braco).forEach((m, i) => {
    const fi = f[i] ?? 0;
    T += fi;
    tau_B = soma(tau_B, cross(m.posicao_B, vec3(0, 0, fi)));
    tau_B = soma(tau_B, vec3(0, 0, -m.sentido * p.kappa * fi));
  });
  return { T, tau_B };
}

/** Derivada do estado: mesma forma do estado, cada campo é d(campo)/dt. */
export interface DerivadaQuad {
  pos_W: Vec3;
  vel_W: Vec3;
  q_WB: Quat;
  omega_B: Vec3;
  motores: Quatro;
}

const saturarOmega = (w: number, p: ParametrosQuad) => Math.min(p.omegaMax, Math.max(0, w));

/** ẋ = f(x, u): as equações do topo do arquivo, uma linha cada. */
export function derivadaQuad(s: EstadoQuad, u: EntradaQuad, p: ParametrosQuad): DerivadaQuad {
  const { T, tau_B } = empuxoETorque(empuxos(s.motores, p), p);

  const vento_W = u.vento_W ?? ZERO;
  const vRel_B = girarInverso(s.q_WB, sub(s.vel_W, vento_W));
  const arrasto_B = escala(hadamard(p.arrasto, vRel_B), -1);
  const forcaCorpo_B = soma(vec3(0, 0, T), arrasto_B);
  const forca_W = soma(girar(s.q_WB, forcaCorpo_B), u.forcaExterna_W ?? ZERO);
  const acel_W = somaEscalada(GRAVIDADE_W, forca_W, 1 / p.massa);

  const Jw = hadamard(p.inercia, s.omega_B);
  const alfa_B = divComp(sub(tau_B, cross(s.omega_B, Jw)), p.inercia);

  const motores = s.motores.map(
    (w, i) => (saturarOmega(u.omegaCmd[i] ?? 0, p) - w) / p.tauMotor,
  ) as Quatro;

  return {
    pos_W: s.vel_W,
    vel_W: acel_W,
    q_WB: derivadaQ(s.q_WB, s.omega_B),
    omega_B: alfa_B,
    motores,
  };
}

// --------------------------------------------------------------- integração

/** Achata o estado em 17 números: [p(3), v(3), q(4), ω(3), Ω(4)]. */
export function paraVetorQuad(s: EstadoQuad | DerivadaQuad): number[] {
  const { pos_W: p, vel_W: v, q_WB: q, omega_B: w } = s;
  return [p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z, ...s.motores];
}

export function deVetorQuad(x: readonly number[]): EstadoQuad {
  const n = (i: number) => x[i] ?? 0;
  return {
    pos_W: vec3(n(0), n(1), n(2)),
    vel_W: vec3(n(3), n(4), n(5)),
    q_WB: quat(n(6), n(7), n(8), n(9)),
    omega_B: vec3(n(10), n(11), n(12)),
    motores: [n(13), n(14), n(15), n(16)],
  };
}

/**
 * RK4 sobre o vetor achatado, depois normaliza o quatérnio (o RK4 não sabe
 * que q tem que ser unitário, então ele "escorrega" um pouco a cada passo).
 */
export function passoRK4Quad(
  s: EstadoQuad,
  u: EntradaQuad,
  p: ParametrosQuad,
  dt: number,
): EstadoQuad {
  const f = (x: readonly number[]) => paraVetorQuad(derivadaQuad(deVetorQuad(x), u, p));
  const novo = deVetorQuad(passoRK4(paraVetorQuad(s), f, dt));
  return { ...novo, q_WB: normalizarQ(novo.q_WB) };
}

/**
 * Euler semi-implícito em 3D: primeiro as "velocidades" (v, ω, Ω), depois as
 * "posições" (p, q) usando as velocidades NOVAS. A atitude avança pelo mapa
 * exponencial, q ← q ⊗ exp(ω·dt), que é exato para ω constante no passo e já
 * mantém q unitário.
 */
export function passoSemiImplicitoQuad(
  s: EstadoQuad,
  u: EntradaQuad,
  p: ParametrosQuad,
  dt: number,
): EstadoQuad {
  const d = derivadaQuad(s, u, p);
  const vel_W = somaEscalada(s.vel_W, d.vel_W, dt);
  const omega_B = somaEscalada(s.omega_B, d.omega_B, dt);
  const motores = s.motores.map((w, i) => w + (d.motores[i] ?? 0) * dt) as Quatro;
  return {
    pos_W: somaEscalada(s.pos_W, vel_W, dt),
    vel_W,
    q_WB: normalizarQ(mul(s.q_WB, exp(escala(omega_B, dt)))),
    omega_B,
    motores,
  };
}

export function passoQuad(
  nome: NomeIntegrador,
  s: EstadoQuad,
  u: EntradaQuad,
  p: ParametrosQuad,
  dt: number,
): EstadoQuad {
  return nome === 'rk4' ? passoRK4Quad(s, u, p, dt) : passoSemiImplicitoQuad(s, u, p, dt);
}

// ------------------------------------------------------------ grandezas úteis

/** Momento angular no mundo, L_W = R · J · ω_B (conservado sem torques). */
export const momentoAngular_W = (s: EstadoQuad, p: ParametrosQuad): Vec3 =>
  girar(s.q_WB, hadamard(p.inercia, s.omega_B));

/** Energia cinética de rotação, ½ ωᵀ J ω. */
export const energiaRotacao = (s: EstadoQuad, p: ParametrosQuad): number => {
  const w = s.omega_B;
  const J = p.inercia;
  return 0.5 * (J.x * w.x * w.x + J.y * w.y * w.y + J.z * w.z * w.z);
};

/** Velocidade no corpo, v_B = R⁻¹ · v_W. */
export const velocidadeCorpo = (s: EstadoQuad): Vec3 => girar(conj(s.q_WB), s.vel_W);
