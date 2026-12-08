import { deEuler, type Quat } from '../core/quat';
import { vec3, type Vec3 } from '../core/vec3';

/**
 * Pilotagem manual: converte a posição dos manches em referências para a
 * cascata. Não sabe de teclado nem gamepad (isso fica em src/ui/entrada.ts);
 * recebe só números em [−1, 1].
 *
 * Sentidos dos manches (modo 2, o padrão de rádios de FPV):
 *   rolagem   +1 = direita      → rolar para a direita (φ > 0 em FLU)
 *   arfagem   +1 = para frente  → nariz para baixo (θ > 0 em FLU), anda para frente
 *   guinada   +1 = direita      → virar à direita (ψ diminui: ψ > 0 é para a esquerda)
 *   acelerador −1 = zero, 0 = empuxo de hover, +1 = empuxo máximo
 *
 * O acelerador com o hover no centro não é o que um rádio real faz (lá o
 * manche não volta ao centro), mas deixa dar para pilotar no teclado.
 */
export interface Manches {
  rolagem: number;
  arfagem: number;
  guinada: number;
  acelerador: number;
}

export const MANCHES_NEUTROS: Manches = { rolagem: 0, arfagem: 0, guinada: 0, acelerador: 0 };

export interface ConfigManual {
  /** inclinação máxima no modo ângulo, rad */
  anguloMax: number;
  /** taxa de guinada máxima no modo ângulo, rad/s */
  taxaGuinadaAngulo: number;
  /** taxas máximas no modo acro (rolagem, arfagem, guinada), rad/s */
  taxasAcro: Vec3;
  /** "expo" do acro, 0 a 1: suaviza o centro do manche (como no Betaflight) */
  expo: number;
}

const RAD = Math.PI / 180;

export const CONFIG_MANUAL_PADRAO: ConfigManual = {
  anguloMax: 30 * RAD,
  taxaGuinadaAngulo: 150 * RAD,
  taxasAcro: vec3(500 * RAD, 500 * RAD, 300 * RAD),
  expo: 0.4,
};

const limitar = (v: number) => Math.min(1, Math.max(-1, v));

/** Curva expo: s·(1 − e) + s³·e. Mantém ±1 nas pontas e fica mais suave no centro. */
export const curvaExpo = (s: number, e: number): number => {
  const v = limitar(s);
  return v * (1 - e) + v * v * v * e;
};

/** Empuxo total a partir do acelerador, com o hover (m·g) no centro. */
export function empuxoDoAcelerador(acelerador: number, hover: number, maximo: number): number {
  const a = limitar(acelerador);
  return a >= 0 ? hover + a * (maximo - hover) : hover * (1 + a);
}

/**
 * Modo ângulo: manches de rolagem/arfagem viram ângulos, o de guinada vira
 * taxa (integrada em ψ_ref). O empuxo é dividido por cos(inclinação) para o
 * drone não afundar ao inclinar (uma ajuda que o rádio real não dá).
 */
export function referenciaAngulo(
  m: Manches,
  psiRef: number,
  dt: number,
  hover: number,
  maximo: number,
  c: ConfigManual = CONFIG_MANUAL_PADRAO,
): { qRef_WB: Quat; psiRef: number; T: number } {
  const phi = limitar(m.rolagem) * c.anguloMax;
  const theta = limitar(m.arfagem) * c.anguloMax;
  const psi = psiRef - limitar(m.guinada) * c.taxaGuinadaAngulo * dt;
  const inclinacao = Math.max(Math.cos(phi) * Math.cos(theta), 0.5);
  const T = Math.min(maximo, empuxoDoAcelerador(m.acelerador, hover, maximo) / inclinacao);
  return { qRef_WB: deEuler({ phi, theta, psi }), psiRef: psi, T };
}

/** Modo acro: manches viram taxas angulares no corpo; o empuxo vai direto. */
export function referenciaAcro(
  m: Manches,
  hover: number,
  maximo: number,
  c: ConfigManual = CONFIG_MANUAL_PADRAO,
): { omegaRef_B: Vec3; T: number } {
  return {
    omegaRef_B: vec3(
      curvaExpo(m.rolagem, c.expo) * c.taxasAcro.x,
      curvaExpo(m.arfagem, c.expo) * c.taxasAcro.y,
      -curvaExpo(m.guinada, c.expo) * c.taxasAcro.z,
    ),
    T: empuxoDoAcelerador(m.acelerador, hover, maximo),
  };
}
