import { criarRng } from '../core/rng';
import { cross, distancia, normalizar, somaEscalada, sub, vec3, type Vec3 } from '../core/vec3';
import { lancarRaio } from '../world/raycast';
import type { GradeVoxels } from '../world/gradeVoxels';

/**
 * Fase extra: os dois sensores que dizem algo sobre o destino (D15, D16).
 *
 * Bússola (D15): como um rádio-farol. A cada leitura devolve a DIREÇÃO
 * (unitária, 3D: azimute e elevação) da posição do drone até o destino,
 * nunca a distância. Ruído opcional: a direção é girada por um ângulo
 * pequeno (σ em graus) em torno de um eixo perpendicular sorteado.
 *
 * Marcador (D16): o destino tem um marcador que o drone reconhece quando
 * ele está a menos de `alcanceMarcador` e nenhuma parede fica no meio
 * (raio no mundo verdadeiro, como o LIDAR). Visto o marcador, o drone
 * passa a saber a posição do destino.
 *
 * Os dois leem a posição verdadeira do destino, mas só entregam o que um
 * sensor de verdade entregaria. O planejador nunca vê o destino direto.
 */

export interface ConfigBussola {
  /** desvio-padrão do erro de direção, graus */
  ruidoGraus: number;
  /** distância em que o marcador do destino é reconhecido, m */
  alcanceMarcador: number;
}

export const BUSSOLA_PADRAO: ConfigBussola = { ruidoGraus: 0, alcanceMarcador: 6 };

const RAD = Math.PI / 180;

export class Bussola {
  readonly config: ConfigBussola;
  private readonly rng: () => number;

  constructor(
    /** posição VERDADEIRA do destino (só o sensor sabe) */
    private readonly destino_W: Vec3,
    config: Partial<ConfigBussola> = {},
    seed = 1,
  ) {
    this.config = { ...BUSSOLA_PADRAO, ...config };
    this.rng = criarRng(seed * 7919 + 13);
  }

  /** Direção (unitária) do drone até o destino, com ruído angular. */
  direcao(pos_W: Vec3): Vec3 {
    const d = normalizar(sub(this.destino_W, pos_W), vec3(1, 0, 0));
    const sigma = this.config.ruidoGraus * RAD;
    if (sigma === 0) return d;
    // eixo perpendicular a d, sorteado; ângulo gaussiano (Box–Muller)
    const auxiliar = Math.abs(d.z) < 0.9 ? vec3(0, 0, 1) : vec3(1, 0, 0);
    const e1 = normalizar(cross(d, auxiliar));
    const e2 = cross(d, e1);
    const fi = 2 * Math.PI * this.rng();
    const u = Math.max(this.rng(), 1e-12);
    const ang = sigma * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * this.rng());
    const eixo = somaEscalada(somaEscalada(vec3(0, 0, 0), e1, Math.cos(fi)), e2, Math.sin(fi));
    // gira d por `ang` em torno de `eixo` (perpendicular): d cos + (eixo × d) sen
    return normalizar(
      somaEscalada(somaEscalada(vec3(0, 0, 0), d, Math.cos(ang)), cross(eixo, d), Math.sin(ang)),
    );
  }

  /** O marcador está à vista? Se sim, devolve a posição do destino. */
  marcador(pos_W: Vec3, mundo: GradeVoxels): Vec3 | null {
    const dist = distancia(pos_W, this.destino_W);
    if (dist > this.config.alcanceMarcador) return null;
    if (dist < 1e-6) return this.destino_W;
    const dir = sub(this.destino_W, pos_W);
    const r = lancarRaio(mundo, pos_W, normalizar(dir), dist);
    return r.tipo === 'nada' ? this.destino_W : null;
  }
}
