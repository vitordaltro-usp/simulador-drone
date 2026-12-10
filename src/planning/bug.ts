import { distancia, vec3, type Vec3 } from '../core/vec3';

/**
 * Fase extra: algoritmo "Bug de bússola", para comparar com o planejador por
 * mapa (D17). Ele não guarda mapa nenhum: decide só com a varredura atual
 * do LIDAR (os pontos perto do plano horizontal do drone) e com a direção
 * do destino. Voa numa altura fixa, em 2D.
 *
 *              caminho livre na direção do destino
 *   ┌──────► RUMO ──────────────────────────────┐
 *   │          │ parede a menos de dSeguranca     │
 *   │          ▼                                  │
 *   │      CONTORNO: segue a parede com ela à direita, a dRef
 *   │          │                                  │
 *   └──────────┘ andou ≥ minContorno, a direção do destino está livre
 *                 e aponta para longe da parede
 *
 * É a família "Bug" de Lumelsky & Stepanov (1987), na versão mais simples
 * (sem a "linha M" do Bug2, que exige saber onde o destino está). Ela pode
 * andar em círculo em labirintos e armadilhas em U: é justamente isso que a
 * comparação quer mostrar.
 *
 * Seguir parede pelo ponto mais próximo: com q = ponto de parede mais perto
 * e n = (drone − q)/|drone − q| (aponta da parede para o drone), a tangente
 * com a parede à direita é t = (n.y, −n.x). A velocidade pedida é
 *   v = vMax · normalizar(t + kDist · (dRef − d) · n)
 * que anda ao longo da parede e corrige a distância. Nas quinas o ponto mais
 * perto muda de parede e a tangente gira sozinha.
 */

export interface ConfigBug {
  /** velocidade de cruzeiro, m/s */
  vMax: number;
  /** distância da parede ao contornar, m */
  dRef: number;
  /** parede mais perto que isto na direção de voo → começa a contornar, m */
  dSeguranca: number;
  /** meia largura do "corredor" conferido à frente, m */
  meiaLargura: number;
  /** ganho da correção de distância à parede, 1/m */
  kDist: number;
  /** distância mínima andada contornando antes de poder sair, m */
  minContorno: number;
}

export const BUG_PADRAO: ConfigBug = {
  vMax: 1,
  dRef: 0.6,
  dSeguranca: 0.8,
  meiaLargura: 0.3,
  kDist: 3,
  minContorno: 0.5,
};

export type EstadoBug = 'rumo' | 'contorno';

/** Pontos 2D (x, y) de parede vistos na varredura atual. */
export type Pontos2D = readonly { x: number; y: number }[];

const unit2 = (x: number, y: number): { x: number; y: number } => {
  const n = Math.hypot(x, y);
  return n > 1e-9 ? { x: x / n, y: y / n } : { x: 1, y: 0 };
};

/**
 * Distância livre à frente na direção h (unitária 2D): o ponto de parede
 * mais perto dentro de um corredor de meia largura `meiaLargura`. ∞ = nada.
 */
export function livreNaDirecao(
  pos: { x: number; y: number },
  h: { x: number; y: number },
  pontos: Pontos2D,
  meiaLargura: number,
): number {
  let min = Infinity;
  for (const p of pontos) {
    const rx = p.x - pos.x;
    const ry = p.y - pos.y;
    const frente = rx * h.x + ry * h.y;
    if (frente <= 0) continue;
    const lado = Math.abs(rx * h.y - ry * h.x);
    if (lado < meiaLargura && frente < min) min = frente;
  }
  return min;
}

export class PilotoBug {
  estado: EstadoBug = 'rumo';
  readonly config: ConfigBug;
  /** quantas vezes começou a contornar */
  contornos = 0;
  /** distância andada desde que começou o contorno atual, m */
  private andadoContorno = 0;
  private ultimaPos: Vec3 | null = null;

  constructor(config: Partial<ConfigBug> = {}) {
    this.config = { ...BUG_PADRAO, ...config };
  }

  /**
   * Um ciclo: devolve a velocidade horizontal desejada (z = 0).
   * `dir_W` = direção da bússola (3D; só a parte horizontal conta).
   */
  decidir(pos_W: Vec3, dir_W: Vec3, pontos: Pontos2D): Vec3 {
    const c = this.config;
    if (this.ultimaPos) this.andadoContorno += distancia(pos_W, this.ultimaPos);
    this.ultimaPos = pos_W;
    const h = unit2(dir_W.x, dir_W.y);
    const livreH = livreNaDirecao(pos_W, h, pontos, c.meiaLargura);

    // ponto de parede mais perto (2D)
    let q: { x: number; y: number } | null = null;
    let d = Infinity;
    for (const p of pontos) {
      const dp = Math.hypot(p.x - pos_W.x, p.y - pos_W.y);
      if (dp < d) {
        d = dp;
        q = p;
      }
    }

    if (this.estado === 'rumo') {
      if (livreH > c.dSeguranca) return vec3(c.vMax * h.x, c.vMax * h.y, 0);
      this.estado = 'contorno';
      this.contornos++;
      this.andadoContorno = 0;
    }

    // contorno
    if (!q) {
      // perdeu a parede de vista: volta ao rumo
      this.estado = 'rumo';
      return vec3(c.vMax * h.x, c.vMax * h.y, 0);
    }
    const n = unit2(pos_W.x - q.x, pos_W.y - q.y);
    const saida = h.x * n.x + h.y * n.y > 0;
    if (this.andadoContorno >= c.minContorno && saida && livreH > c.dSeguranca + c.meiaLargura) {
      this.estado = 'rumo';
      return vec3(c.vMax * h.x, c.vMax * h.y, 0);
    }
    const t = { x: n.y, y: -n.x };
    const corr = c.kDist * (c.dRef - d);
    const v = unit2(t.x + corr * n.x, t.y + corr * n.y);
    return vec3(c.vMax * v.x, c.vMax * v.y, 0);
  }
}
