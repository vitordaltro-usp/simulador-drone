import { vec3, type Vec3 } from '../core/vec3';
import { geometriaX, type Quatro } from '../physics/quadricoptero';

/**
 * Mixer do Quad X: (T, τ_B) → empuxo de cada motor (f1..f4).
 *
 * A física (quadricoptero.ts) faz o caminho de ida, que é linear:
 *
 *   ┌ T  ┐   ┌  1    1    1    1 ┐ ┌f1┐       d = braço/√2
 *   │ τx │ = │ −d   +d   +d   −d │ │f2│       κ = torque/empuxo da hélice
 *   │ τy │   │ −d   +d   −d   +d │ │f3│
 *   └ τz ┘   └ −κ   −κ   +κ   +κ ┘ └f4┘
 *
 * As linhas da matriz são ortogonais entre si, então a inversa é só a
 * transposta dividida pela norma² de cada linha (4, 4d², 4d², 4κ²):
 *
 *   f_i = T/4 + (r_y,i · τx − r_x,i · τy) / (4d²) − s_i · τz / (4κ)
 *
 * Saturação (cada motor só faz 0 ≤ f ≤ f_max), com prioridades como no
 * PX4 e no "airmode" de FPV: rolagem/arfagem > empuxo total > guinada.
 *   1. se a diferença pedida entre motores para rolagem/arfagem não cabe,
 *      reduz rolagem e arfagem na mesma proporção (mantém a direção);
 *   2. desloca o empuxo total para cima ou para baixo até tudo caber;
 *   3. a guinada entra com o que sobrar de folga.
 * Ficar de pé importa mais que manter a altura, que importa mais que o rumo.
 */
export interface SaidaMixerX {
  f: Quatro;
  /** true se T ou τ pedidos não puderam ser atendidos */
  saturado: boolean;
  /** fração da guinada pedida que coube (1 = toda) */
  fracaoGuinada: number;
}

/** Coeficientes da inversa: f_i = T/4 + c_i · τ. */
export function coeficientesMixer(braco: number, kappa: number): Vec3[] {
  const d = braco / Math.SQRT2;
  return geometriaX(braco).map((m) =>
    vec3(m.posicao_B.y / (4 * d * d), -m.posicao_B.x / (4 * d * d), -m.sentido / (4 * kappa)),
  );
}

const quatro = (fn: (i: number) => number): Quatro => [fn(0), fn(1), fn(2), fn(3)];

export function misturarX(
  T: number,
  tau_B: Vec3,
  braco: number,
  kappa: number,
  fMax: number,
): SaidaMixerX {
  const c = coeficientesMixer(braco, kappa);
  const cx = (i: number) => c[i]?.x ?? 0;
  const cy = (i: number) => c[i]?.y ?? 0;
  const cz = (i: number) => c[i]?.z ?? 0;

  // Parte de rolagem/arfagem e parte de guinada, separadas.
  let rp = quatro((i) => cx(i) * tau_B.x + cy(i) * tau_B.y);
  const yaw = quatro((i) => cz(i) * tau_B.z);
  let saturado = false;

  // 1. Rolagem/arfagem cabem? A diferença entre o maior e o menor motor não pode passar de f_max.
  const amplitude = Math.max(...rp) - Math.min(...rp);
  if (amplitude > fMax) {
    const k = fMax / amplitude;
    rp = quatro((i) => (rp[i] ?? 0) * k);
    saturado = true;
  }

  // 2. Empuxo médio: o mais perto possível de T/4 sem tirar nenhum motor de [0, f_max].
  const minimo = -Math.min(...rp);
  const maximo = fMax - Math.max(...rp);
  const medio = Math.min(maximo, Math.max(minimo, T / 4));
  if (Math.abs(medio - T / 4) > 1e-12) saturado = true;
  const base = quatro((i) => medio + (rp[i] ?? 0));

  // 3. Guinada com a folga que sobrou: maior k ∈ [0, 1] com 0 ≤ base + k·yaw ≤ f_max.
  let k = 1;
  for (let i = 0; i < 4; i++) {
    const b = base[i] ?? 0;
    const y = yaw[i] ?? 0;
    if (y > 0) k = Math.min(k, (fMax - b) / y);
    else if (y < 0) k = Math.min(k, -b / y);
  }
  k = Math.max(0, k);
  if (k < 1 - 1e-12) saturado = true;

  return { f: quatro((i) => (base[i] ?? 0) + k * (yaw[i] ?? 0)), saturado, fracaoGuinada: k };
}
