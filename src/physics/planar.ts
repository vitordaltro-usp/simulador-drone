/**
 * Quadricóptero planar (Fase 1): 3 graus de liberdade no plano y-z do mundo.
 *
 * O drone só se move em y (norte) e z (cima) e só gira em torno do eixo x
 * (rolagem φ). É o mesmo problema do 3D com menos dimensões: a física, o
 * controle em cascata e o mixer têm a mesma forma. Derivação em
 * docs/fase1-modelo.md.
 *
 * Convenções (docs/convencoes.md): SI, mundo ENU, corpo FLU. A rolagem φ é
 * positiva pela regra da mão direita em torno de +x, então φ > 0 inclina o
 * empuxo para -y:
 *
 *   empuxo no mundo = F · (−sin φ, cos φ)        (componentes y, z)
 *
 * Dois "rotores", um de cada lado do corpo, a uma distância `braco` do centro:
 *   - esquerdo: em +y_B (no quad X real, M2 e M3 juntos)
 *   - direito:  em −y_B (no quad X real, M1 e M4 juntos)
 *
 * Equações de movimento (Newton-Euler no plano):
 *   m · ÿ = −F · sin φ
 *   m · z̈ =  F · cos φ − m · g
 *   I · φ̈ =  M,          com F = f_esq + f_dir  e  M = braco · (f_esq − f_dir)
 */

export const G = 9.81; // m/s²

/** Estado do drone planar. Sufixo _W omitido: tudo aqui está no mundo. */
export interface EstadoPlanar {
  /** posição horizontal (norte), m */
  y: number;
  /** altura, m */
  z: number;
  /** rolagem, rad (positiva gira o empuxo para −y) */
  phi: number;
  /** velocidade em y, m/s */
  vy: number;
  /** velocidade em z, m/s */
  vz: number;
  /** velocidade angular em torno de x, rad/s */
  omega: number;
}

export interface ParametrosPlanar {
  /** massa, kg */
  massa: number;
  /** momento de inércia em torno de x, kg·m² */
  inercia: number;
  /** braço de alavanca de cada rotor em relação ao centro, m */
  braco: number;
  /** empuxo máximo de cada rotor (lado), N */
  empuxoMaxRotor: number;
}

/**
 * Preset "Crazyflie 2.0" (decisão D1). Valores de Förster (2015, ETH Zurich),
 * como citados em Luis & Le Ny (2016, arXiv:1608.05786):
 *   massa 27 g, Ixx = 1,395e-5 kg·m², braço (centro → motor) ≈ 46 mm,
 *   empuxo máximo ≈ 0,148 N por motor (calculado da curva PWM → rpm → empuxo).
 * No X, cada lado tem dois motores e o braço de rolagem é L/√2.
 */
export const CRAZYFLIE: ParametrosPlanar = {
  massa: 0.027,
  inercia: 1.395e-5,
  braco: 0.046 / Math.SQRT2,
  empuxoMaxRotor: 2 * 0.148,
};

/** Empuxo pedido a cada rotor, N. A física satura em [0, empuxoMaxRotor]. */
export interface EntradaPlanar {
  fEsq: number;
  fDir: number;
}

export function estadoInicial(y = 0, z = 0): EstadoPlanar {
  return { y, z, phi: 0, vy: 0, vz: 0, omega: 0 };
}

export function saturar(valor: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, valor));
}

/** Empuxo total F e momento M que os rotores realmente produzem. */
export function forcaETorque(
  u: EntradaPlanar,
  p: ParametrosPlanar,
): { F: number; M: number; fEsq: number; fDir: number } {
  // Um rotor não puxa para baixo nem passa do máximo.
  const fEsq = saturar(u.fEsq, 0, p.empuxoMaxRotor);
  const fDir = saturar(u.fDir, 0, p.empuxoMaxRotor);
  return { F: fEsq + fDir, M: p.braco * (fEsq - fDir), fEsq, fDir };
}

/**
 * Vetor de estado na ordem [posições..., velocidades...]:
 *   [y, z, φ, vy, vz, ω]
 * Essa ordem permite ao Euler semi-implícito separar as duas metades.
 */
export type VetorEstado = number[];

export function paraVetor(s: EstadoPlanar): VetorEstado {
  return [s.y, s.z, s.phi, s.vy, s.vz, s.omega];
}

export function deVetor(x: VetorEstado): EstadoPlanar {
  const [y = 0, z = 0, phi = 0, vy = 0, vz = 0, omega = 0] = x;
  return { y, z, phi, vy, vz, omega };
}

/**
 * Derivada do estado, ẋ = f(x, u): a dinâmica do drone em uma linha por equação.
 * `F` e `M` já são o empuxo total e o momento depois da saturação.
 */
export function derivada(x: VetorEstado, F: number, M: number, p: ParametrosPlanar): VetorEstado {
  const [, , phi = 0, vy = 0, vz = 0, omega = 0] = x;
  const ay = (-F * Math.sin(phi)) / p.massa;
  const az = (F * Math.cos(phi)) / p.massa - G;
  const alfa = M / p.inercia;
  return [vy, vz, omega, ay, az, alfa];
}
