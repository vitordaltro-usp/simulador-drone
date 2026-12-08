import { criarRng } from '../core/rng';
import { vec3, type Vec3 } from '../core/vec3';
import { segmentoLivre } from '../planning/linhaDeVisada';
import { capsulaAgente, type Agente, type TipoAgente } from '../world/agentes';
import { distanciaPontoCapsula, pontoNoEixo } from '../world/geometria';
import type { GradeVoxels } from '../world/gradeVoxels';

/**
 * Sensor simples de detecção por alcance (Fase 5, antes do LIDAR da Fase 6).
 *
 * Modelo: a cada leitura (20 Hz), o drone "vê" todo agente que estiver
 *   1. a até `alcance` metros (da superfície do agente), e
 *   2. com linha de visada livre: o segmento do drone até o ponto do eixo do
 *      agente mais perto dele não atravessa nenhum voxel do mundo.
 *
 * Para cada um, devolve a posição medida (com ruído gaussiano opcional), o
 * tipo e o id. Simplificações assumidas (as duas caem na Fase 6):
 *   - o sensor já "classifica" o objeto (sabe se é pássaro ou pessoa e o
 *     tamanho);
 *   - o id vem junto, ou seja, a associação de dados (qual medida é de qual
 *     objeto) é perfeita.
 *
 * Este é o único lugar da Fase 5 que lê o mundo verdadeiro dos agentes; o
 * planejador só recebe o que o sensor mediu (via o rastreador).
 */

export interface Deteccao {
  id: number;
  tipo: TipoAgente;
  /** ponto de referência do agente, medido, m (ENU) */
  pos_W: Vec3;
  /** instante da medida, s */
  tempo: number;
}

export interface ConfigSensor {
  /** alcance, m */
  alcance: number;
  /** desvio-padrão do ruído de posição, m (0 = perfeito) */
  ruido: number;
  /** taxa de leitura, Hz */
  frequencia: number;
}

export const SENSOR_PADRAO: ConfigSensor = { alcance: 5, ruido: 0, frequencia: 20 };

export class SensorAlcance {
  private readonly rng: () => number;

  constructor(
    public config: ConfigSensor = { ...SENSOR_PADRAO },
    seed = 1,
  ) {
    this.rng = criarRng(seed);
  }

  /** Normal(0, 1) por Box–Muller (com o RNG com seed). */
  private gaussiana(): number {
    const u = Math.max(this.rng(), 1e-12);
    const v = this.rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  /** O agente está visível a partir de `pos_W`? (alcance + linha de visada) */
  visivel(pos_W: Vec3, a: Agente, mundo: GradeVoxels | null): boolean {
    const cap = capsulaAgente(a);
    if (distanciaPontoCapsula(pos_W, cap) > this.config.alcance) return false;
    if (!mundo) return true;
    // margem 0 e sem chão: só bloqueia se o raio de visada atravessar um voxel
    return segmentoLivre(mundo, 0, pos_W, pontoNoEixo(pos_W, cap), false);
  }

  ler(
    pos_W: Vec3,
    agentes: readonly Agente[],
    mundo: GradeVoxels | null,
    tempo: number,
  ): Deteccao[] {
    const s = this.config.ruido;
    const saida: Deteccao[] = [];
    for (const a of agentes) {
      if (!this.visivel(pos_W, a, mundo)) continue;
      const p = a.pos_W;
      const medida =
        s > 0
          ? vec3(
              p.x + s * this.gaussiana(),
              p.y + s * this.gaussiana(),
              // a pessoa está no chão: o sensor não erra a altura dela
              a.tipo === 'pessoa' ? p.z : p.z + s * this.gaussiana(),
            )
          : p;
      saida.push({ id: a.id, tipo: a.tipo, pos_W: medida, tempo });
    }
    return saida;
  }
}
