import { distancia, norma, type Vec3 } from '../core/vec3';

/**
 * Missão por waypoints: a referência do laço de posição pula de um ponto para
 * o próximo quando o drone chega perto (e quase parado) do atual. Sem
 * trajetória suave ainda; isso é a Fase 4.
 */
export interface Waypoint {
  pos_W: Vec3;
  /** guinada desejada no ponto, rad */
  psi: number;
}

export class Missao {
  indice = 0;
  /** tempo parado no waypoint atual, s */
  private tempoNoPonto = 0;

  constructor(
    public pontos: Waypoint[],
    /** distância para considerar que chegou, m */
    public raio = 0.1,
    /** velocidade máxima para considerar que chegou, m/s */
    public velMax = 0.3,
    /** quanto tempo esperar em cada ponto, s */
    public espera = 0.5,
    /** recomeçar do primeiro ponto ao terminar */
    public repetir = true,
  ) {}

  get atual(): Waypoint | undefined {
    return this.pontos[this.indice];
  }

  get terminou(): boolean {
    return (
      !this.repetir && this.indice >= this.pontos.length - 1 && this.tempoNoPonto >= this.espera
    );
  }

  reiniciar(): void {
    this.indice = 0;
    this.tempoNoPonto = 0;
  }

  /** Avança o índice se o drone chegou ao ponto atual. Devolve o ponto a seguir. */
  atualizar(pos_W: Vec3, vel_W: Vec3, dt: number): Waypoint | undefined {
    const alvo = this.atual;
    if (!alvo) return undefined;
    const chegou = distancia(pos_W, alvo.pos_W) < this.raio && norma(vel_W) < this.velMax;
    this.tempoNoPonto = chegou ? this.tempoNoPonto + dt : 0;
    if (this.tempoNoPonto >= this.espera) {
      if (this.indice < this.pontos.length - 1) {
        this.indice++;
        this.tempoNoPonto = 0;
      } else if (this.repetir) {
        this.indice = 0;
        this.tempoNoPonto = 0;
      }
    }
    return this.atual;
  }
}
