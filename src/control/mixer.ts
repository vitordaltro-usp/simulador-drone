import { saturar, type EntradaPlanar, type ParametrosPlanar } from '../physics/planar';

/**
 * Mixer do drone planar: converte o empuxo total F e o momento M pedidos pelo
 * controlador em empuxo de cada rotor. É a inversa de
 *
 *   F = f_esq + f_dir
 *   M = braco · (f_esq − f_dir)
 *
 * ou seja,
 *
 *   f_esq = F/2 + M/(2·braco)
 *   f_dir = F/2 − M/(2·braco)
 *
 * Saturação com prioridade para o momento (como o "airmode" de FPV e o mixer
 * do PX4): manter o drone de pé importa mais que manter a altura. Se os dois
 * não cabem em [0, fMax]:
 *   1. o momento é limitado ao que cabe com os rotores no extremo (diferença máx = fMax);
 *   2. o empuxo total é deslocado para cima ou para baixo até os dois rotores
 *      caberem, preservando a diferença entre eles (o momento).
 */
export interface SaidaMixer {
  u: EntradaPlanar;
  /** true se F ou M pedidos não puderam ser atendidos */
  saturado: boolean;
}

export function misturar(F: number, M: number, p: ParametrosPlanar): SaidaMixer {
  const fMax = p.empuxoMaxRotor;
  const metadeDif = saturar(M / (2 * p.braco), -fMax / 2, fMax / 2);
  // Faixa de empuxo médio que mantém os dois rotores em [0, fMax].
  const medio = saturar(F / 2, Math.abs(metadeDif), fMax - Math.abs(metadeDif));
  const fEsq = medio + metadeDif;
  const fDir = medio - metadeDif;
  const ideal = F / 2 + M / (2 * p.braco);
  const saturado = Math.abs(fEsq - ideal) > 1e-12 || Math.abs(fDir - (F - ideal)) > 1e-12;
  return { u: { fEsq, fDir }, saturado };
}
