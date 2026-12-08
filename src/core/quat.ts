import { cross, dot, escala, soma, vec3, type Vec3 } from './vec3';

/**
 * Quatérnios unitários para rotações (decisão D2).
 *
 * Convenção de Hamilton, ordem (w, x, y, z), w escalar (docs/convencoes.md).
 * `q_WB` é a rotação corpo → mundo:  v_W = q_WB ⊗ v_B ⊗ q_WB*.
 * Referência: J. Solà, "Quaternion kinematics for the error-state Kalman
 * filter" (2017), que usa exatamente esta convenção.
 */
export interface Quat {
  readonly w: number;
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export const quat = (w: number, x: number, y: number, z: number): Quat => ({ w, x, y, z });

export const IDENTIDADE: Quat = quat(1, 0, 0, 0);

/** Parte vetorial (x, y, z). */
export const vetorial = (q: Quat): Vec3 => vec3(q.x, q.y, q.z);

/**
 * Produto de Hamilton p ⊗ q. Compor rotações: (p ⊗ q) aplica q primeiro e
 * depois p. Escrito na forma escalar/vetor:
 *   (pw·qw − pv·qv,  pw·qv + qw·pv + pv × qv)
 */
export function mul(p: Quat, q: Quat): Quat {
  return quat(
    p.w * q.w - p.x * q.x - p.y * q.y - p.z * q.z,
    p.w * q.x + p.x * q.w + p.y * q.z - p.z * q.y,
    p.w * q.y - p.x * q.z + p.y * q.w + p.z * q.x,
    p.w * q.z + p.x * q.y - p.y * q.x + p.z * q.w,
  );
}

/** Conjugado: para quatérnio unitário é a rotação inversa. */
export const conj = (q: Quat): Quat => quat(q.w, -q.x, -q.y, -q.z);

export const normaQ = (q: Quat): number => Math.hypot(q.w, q.x, q.y, q.z);

export function normalizarQ(q: Quat): Quat {
  const n = normaQ(q);
  return quat(q.w / n, q.x / n, q.y / n, q.z / n);
}

/**
 * Gira o vetor v pela rotação q: q ⊗ (0, v) ⊗ q*.
 * Forma expandida equivalente e mais barata (Solà, eq. 107 rearranjada):
 *   v' = v + 2w·(u × v) + 2·u × (u × v),   u = parte vetorial de q
 */
export function girar(q: Quat, v: Vec3): Vec3 {
  const u = vetorial(q);
  const t = escala(cross(u, v), 2);
  return soma(soma(v, escala(t, q.w)), cross(u, t));
}

/** Rotação inversa de v (por exemplo, mundo → corpo quando q = q_WB). */
export const girarInverso = (q: Quat, v: Vec3): Vec3 => girar(conj(q), v);

/** Rotação de `angulo` rad em torno do eixo unitário `eixo` (regra da mão direita). */
export function deEixoAngulo(eixo: Vec3, angulo: number): Quat {
  const s = Math.sin(angulo / 2);
  return quat(Math.cos(angulo / 2), eixo.x * s, eixo.y * s, eixo.z * s);
}

/**
 * Mapa exponencial: vetor de rotação θ = ângulo · eixo → quatérnio.
 * Para θ pequeno usa a série de Taylor (evita dividir por ~0).
 */
export function exp(theta: Vec3): Quat {
  const ang = Math.hypot(theta.x, theta.y, theta.z);
  if (ang < 1e-8) return normalizarQ(quat(1, theta.x / 2, theta.y / 2, theta.z / 2));
  return deEixoAngulo(escala(theta, 1 / ang), ang);
}

/**
 * Mapa logaritmo: quatérnio → vetor de rotação (ângulo · eixo), com o ângulo
 * em [0, π] (escolhe o caminho curto: q e −q são a mesma rotação).
 */
export function log(q: Quat): Vec3 {
  const s = q.w < 0 ? -1 : 1; // caminho curto
  const v = escala(vetorial(q), s);
  const nv = Math.hypot(v.x, v.y, v.z);
  if (nv < 1e-12) return escala(v, 2);
  const ang = 2 * Math.atan2(nv, s * q.w);
  return escala(v, ang / nv);
}

/**
 * Derivada do quatérnio com a velocidade angular no CORPO:
 *   q̇ = ½ · q ⊗ (0, ω_B)
 */
export function derivadaQ(q: Quat, omega_B: Vec3): Quat {
  const d = mul(q, quat(0, omega_B.x, omega_B.y, omega_B.z));
  return quat(d.w / 2, d.x / 2, d.y / 2, d.z / 2);
}

/** Ângulos de Euler (só para exibição e entrada manual), em rad. */
export interface Euler {
  /** rolagem φ, em torno de x */
  readonly phi: number;
  /** arfagem θ, em torno de y (positiva abaixa o nariz, em FLU) */
  readonly theta: number;
  /** guinada ψ, em torno de z (positiva vira para a esquerda) */
  readonly psi: number;
}

/**
 * Euler na sequência Z-Y-X (guinada, depois arfagem, depois rolagem, em eixos
 * do corpo):  q = qz(ψ) ⊗ qy(θ) ⊗ qx(φ).
 */
export function deEuler(e: Euler): Quat {
  const [cf, sf] = [Math.cos(e.phi / 2), Math.sin(e.phi / 2)];
  const [ct, st] = [Math.cos(e.theta / 2), Math.sin(e.theta / 2)];
  const [cp, sp] = [Math.cos(e.psi / 2), Math.sin(e.psi / 2)];
  return quat(
    cp * ct * cf + sp * st * sf,
    cp * ct * sf - sp * st * cf,
    cp * st * cf + sp * ct * sf,
    sp * ct * cf - cp * st * sf,
  );
}

/** Inversa de `deEuler`. Perto de θ = ±90° (gimbal lock) φ e ψ ficam mal definidos. */
export function paraEuler(q: Quat): Euler {
  const { w, x, y, z } = q;
  const phi = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const sinTheta = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  const theta = Math.asin(sinTheta);
  const psi = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { phi, theta, psi };
}

/** Guinada ψ de q (ângulo do eixo x do corpo projetado no plano horizontal). */
export const guinada = (q: Quat): number => paraEuler(q).psi;

/**
 * Matriz de rotação a partir das três colunas (os eixos do corpo escritos no
 * mundo): R = [b1 b2 b3]. As colunas precisam ser ortonormais e com det = +1.
 * Algoritmo de Shepperd (escolhe o maior termo para não dividir por ~0).
 */
export function deColunas(b1: Vec3, b2: Vec3, b3: Vec3): Quat {
  const [r00, r10, r20] = [b1.x, b1.y, b1.z];
  const [r01, r11, r21] = [b2.x, b2.y, b2.z];
  const [r02, r12, r22] = [b3.x, b3.y, b3.z];
  const traco = r00 + r11 + r22;
  let q: Quat;
  if (traco > 0) {
    const s = 2 * Math.sqrt(1 + traco);
    q = quat(s / 4, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s);
  } else if (r00 > r11 && r00 > r22) {
    const s = 2 * Math.sqrt(1 + r00 - r11 - r22);
    q = quat((r21 - r12) / s, s / 4, (r01 + r10) / s, (r02 + r20) / s);
  } else if (r11 > r22) {
    const s = 2 * Math.sqrt(1 + r11 - r00 - r22);
    q = quat((r02 - r20) / s, (r01 + r10) / s, s / 4, (r12 + r21) / s);
  } else {
    const s = 2 * Math.sqrt(1 + r22 - r00 - r11);
    q = quat((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, s / 4);
  }
  return normalizarQ(q.w < 0 ? quat(-q.w, -q.x, -q.y, -q.z) : q);
}

/** Ângulo (rad, em [0, π]) da rotação que leva p a q. */
export function anguloEntre(p: Quat, q: Quat): number {
  const d = Math.abs(p.w * q.w + dot(vetorial(p), vetorial(q)));
  return 2 * Math.acos(Math.min(1, d));
}
