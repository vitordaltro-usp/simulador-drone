import { criarRng } from '../core/rng';
import { girar, type Quat } from '../core/quat';
import { normalizar, somaEscalada, vec3, type Vec3 } from '../core/vec3';
import type { GradeVoxels } from '../world/gradeVoxels';
import { lancarRaio, type TipoRetorno } from '../world/raycast';

/**
 * LIDAR por raycasting (Fase 6).
 *
 * Modelo: um LIDAR "giratório" de vários canais preso no centro do drone.
 * Cada feixe é uma direção fixa no referencial do CORPO (FLU): azimute em
 * volta do eixo z do corpo e elevação acima do plano xy do corpo. A cada
 * varredura (10 Hz), giramos as direções pela atitude ATUAL do drone e
 * lançamos os raios no mundo verdadeiro de voxels (e no chão).
 *
 * Simplificações (registradas no ADR-023):
 *   - a varredura é instantânea (um LIDAR real leva 100 ms para dar a volta,
 *     e o drone anda nesse tempo: "distorção de movimento");
 *   - o sensor sabe a própria pose exata (D10: estado perfeito);
 *   - ruído só na distância, gaussiano, sem retornos falsos nem perdidos;
 *   - os obstáculos móveis da Fase 5 não entram aqui (só paredes e chão).
 *
 * O sensor só devolve pontos e distâncias. Quem decide o que é parede é o
 * mapa de ocupação (mapaOcupacao.ts).
 */

export interface ConfigLidar {
  /** feixes por volta, em cada canal */
  feixesHorizontais: number;
  /** número de canais (camadas de elevação) */
  canais: number;
  /** elevação do canal mais baixo e do mais alto, graus (corpo) */
  elevacaoMin: number;
  elevacaoMax: number;
  /** alcance máximo, m */
  alcance: number;
  /** desvio-padrão do ruído de distância, m */
  ruido: number;
  /** varreduras por segundo, Hz */
  frequencia: number;
  /** direções explícitas no corpo (substituem a grade azimute × elevação) */
  direcoes_B?: readonly Vec3[];
}

/** Padrão: parecido com um LIDAR 3D compacto de 16 canais (ADR-023). */
export const LIDAR_PADRAO: ConfigLidar = {
  feixesHorizontais: 120,
  canais: 16,
  elevacaoMin: -25,
  elevacaoMax: 25,
  alcance: 6,
  ruido: 0.02,
  frequencia: 10,
};

/** Presets para comparar na página. */
export const PRESETS_LIDAR: Record<string, ConfigLidar> = {
  '3D, 16 canais (padrão)': LIDAR_PADRAO,
  '2D, 1 canal': { ...LIDAR_PADRAO, canais: 1, elevacaoMin: 0, elevacaoMax: 0 },
  // O "Multi-ranger deck" do Crazyflie: 5 sensores ToF (frente, trás,
  // esquerda, direita e para cima), alcance de ~4 m.
  'Multi-ranger (5 feixes)': {
    ...LIDAR_PADRAO,
    alcance: 4,
    ruido: 0.01,
    direcoes_B: [vec3(1, 0, 0), vec3(-1, 0, 0), vec3(0, 1, 0), vec3(0, -1, 0), vec3(0, 0, 1)],
  },
};

/** Direções unitárias dos feixes no referencial do corpo. */
export function direcoesLidar(c: ConfigLidar): Vec3[] {
  if (c.direcoes_B) return c.direcoes_B.map((d) => normalizar(d));
  const lista: Vec3[] = [];
  const rad = Math.PI / 180;
  for (let canal = 0; canal < c.canais; canal++) {
    const el =
      c.canais === 1
        ? ((c.elevacaoMin + c.elevacaoMax) / 2) * rad
        : (c.elevacaoMin + ((c.elevacaoMax - c.elevacaoMin) * canal) / (c.canais - 1)) * rad;
    for (let f = 0; f < c.feixesHorizontais; f++) {
      const az = (2 * Math.PI * f) / c.feixesHorizontais;
      lista.push(vec3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)));
    }
  }
  return lista;
}

/** Uma varredura: de onde foi feita e o que cada feixe mediu. */
export interface Varredura {
  tempo: number;
  origem_W: Vec3;
  /** direção de cada feixe no mundo (unitária) */
  direcoes_W: Vec3[];
  /** distância MEDIDA (com ruído) de cada feixe, m */
  distancias: Float32Array;
  /** o que cada feixe tocou (a "verdade", só para desenhar e medir) */
  tipos: TipoRetorno[];
  alcance: number;
  /** desvio-padrão do ruído de distância (o mapa usa no modelo inverso), m */
  ruido: number;
}

/** Ponto medido por um feixe (só os que tocaram algo). */
export function pontoDoFeixe(v: Varredura, n: number): Vec3 {
  return somaEscalada(v.origem_W, v.direcoes_W[n]!, v.distancias[n]!);
}

export class Lidar {
  private readonly rng: () => number;
  private direcoes_B: Vec3[];

  constructor(
    public config: ConfigLidar = { ...LIDAR_PADRAO },
    seed = 1,
  ) {
    this.rng = criarRng(seed);
    this.direcoes_B = direcoesLidar(config);
  }

  get feixes(): number {
    return this.direcoes_B.length;
  }

  /** Normal(0, 1) por Box–Muller (com o RNG com seed). */
  private gaussiana(): number {
    const u = Math.max(this.rng(), 1e-12);
    const v = this.rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }

  /** Faz uma varredura a partir da pose (posição, atitude corpo→mundo). */
  varrer(pos_W: Vec3, q_WB: Quat, mundo: GradeVoxels, tempo: number): Varredura {
    const c = this.config;
    const n = this.direcoes_B.length;
    const direcoes_W: Vec3[] = new Array<Vec3>(n);
    const distancias = new Float32Array(n);
    const tipos: TipoRetorno[] = new Array<TipoRetorno>(n);
    for (let f = 0; f < n; f++) {
      const d = girar(q_WB, this.direcoes_B[f]!);
      const r = lancarRaio(mundo, pos_W, d, c.alcance);
      direcoes_W[f] = d;
      tipos[f] = r.tipo;
      // Só os retornos têm ruído; "nada" é o próprio alcance.
      distancias[f] =
        r.tipo === 'nada' ? c.alcance : Math.max(0, r.distancia + c.ruido * this.gaussiana());
    }
    return {
      tempo,
      origem_W: pos_W,
      direcoes_W,
      distancias,
      tipos,
      alcance: c.alcance,
      ruido: c.ruido,
    };
  }
}
