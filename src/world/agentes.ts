import { criarRng } from '../core/rng';
import { distancia, escala, norma, sub, somaEscalada, vec3, ZERO, type Vec3 } from '../core/vec3';
import { segmentoLivre } from '../planning/linhaDeVisada';
import type { Cenario } from './cenario';
import type { CapsulaVertical } from './geometria';
import type { GradeVoxels } from './gradeVoxels';

/**
 * Obstáculos dinâmicos da Fase 5 (o MUNDO verdadeiro): pássaros voando em 3D
 * e pessoas andando no chão.
 *
 * Comportamento (D9, recomendação do escopo): waypoints aleatórios com seed.
 * Cada agente sorteia um ponto livre, vai até ele em linha reta com uma
 * velocidade sorteada, às vezes para um pouco, e sorteia outro. Os agentes
 * desviam das paredes (só escolhem destinos com o caminho reto livre), mas
 * IGNORAM o drone: o pior caso para quem desvia. Mesma seed = mesmo
 * movimento, sempre (a física do drone não interfere).
 *
 * Formas (cápsulas verticais, ver geometria.ts):
 *   pássaro  esfera de 15 cm de raio (corpo + asas abertas de ~30 cm)
 *   pessoa   cápsula de 25 cm de raio e 1,70 m de altura, de pé no chão
 */

export type TipoAgente = 'passaro' | 'pessoa';

export interface FormaAgente {
  raio: number;
  /** altura total do objeto, m (para a pessoa); 0 = esfera */
  alturaTotal: number;
}

export const FORMAS: Record<TipoAgente, FormaAgente> = {
  passaro: { raio: 0.15, alturaTotal: 0 },
  pessoa: { raio: 0.25, alturaTotal: 1.7 },
};

export interface Agente {
  readonly id: number;
  readonly tipo: TipoAgente;
  /**
   * Ponto de referência: o centro do pássaro; para a pessoa, o ponto do chão
   * entre os pés (z = chão).
   */
  pos_W: Vec3;
  vel_W: Vec3;
  /** destino atual (null = parado esperando) */
  destino_W: Vec3 | null;
  /** velocidade desta perna, m/s */
  velPerna: number;
  /** até quando fica parado, s */
  paradoAte: number;
}

/** Cápsula de um objeto do tipo `tipo` com o ponto de referência em `pos_W`. */
export function capsulaDe(tipo: TipoAgente, pos_W: Vec3): CapsulaVertical {
  const f = FORMAS[tipo];
  if (tipo === 'passaro') return { base_W: pos_W, altura: 0, raio: f.raio };
  // Pessoa: eixo de z = raio até z = alturaTotal − raio (as pontas arredondadas completam).
  return {
    base_W: vec3(pos_W.x, pos_W.y, pos_W.z + f.raio),
    altura: f.alturaTotal - 2 * f.raio,
    raio: f.raio,
  };
}

export const capsulaAgente = (a: Agente): CapsulaVertical => capsulaDe(a.tipo, a.pos_W);

/** Quantos agentes e quão rápidos, por nível de dificuldade. */
export interface Dificuldade {
  passaros: number;
  pessoas: number;
  /** faixa de velocidade sorteada a cada perna, m/s */
  velPassaro: readonly [number, number];
  velPessoa: readonly [number, number];
  /** chance de parar ao chegar num destino, e por quanto tempo (máx.), s */
  chanceParada: number;
  paradaMax: number;
}

export type NomeDificuldade = 'facil' | 'medio' | 'dificil';

export const DIFICULDADES: Record<NomeDificuldade, Dificuldade> = {
  facil: {
    passaros: 2,
    pessoas: 1,
    velPassaro: [0.4, 0.8],
    velPessoa: [0.3, 0.7],
    chanceParada: 0.5,
    paradaMax: 2,
  },
  medio: {
    passaros: 4,
    pessoas: 2,
    velPassaro: [0.6, 1.2],
    velPessoa: [0.4, 1.0],
    chanceParada: 0.3,
    paradaMax: 1.5,
  },
  dificil: {
    passaros: 7,
    pessoas: 4,
    velPassaro: [0.8, 1.6],
    velPessoa: [0.5, 1.2],
    chanceParada: 0.2,
    paradaMax: 1,
  },
};

/** Faixa de altura dos pássaros, m. */
const Z_PASSARO: readonly [number, number] = [0.6, 2.4];
/** Destinos e pontos de nascimento ficam longe da largada e da chegada do drone, m. */
const ZONA_PROTEGIDA = 1.2;
/** Os agentes nascem a pelo menos isto do drone. */
const DISTANCIA_NASCIMENTO = 2.5;

export class Agentes {
  readonly lista: Agente[] = [];
  private readonly rng: () => number;
  private proximoId = 1;
  tempo = 0;

  constructor(
    /** mundo verdadeiro (para os agentes não atravessarem paredes) */
    readonly mundo: GradeVoxels,
    readonly dificuldade: Dificuldade,
    seed: number,
    /** pontos que os agentes evitam como destino (largada e chegada do drone) */
    readonly protegidos: readonly Vec3[] = [],
  ) {
    this.rng = criarRng(seed);
  }

  private sortear(a: number, b: number): number {
    return a + (b - a) * this.rng();
  }

  /** O agente cabe neste ponto, sem encostar nas paredes? */
  cabe(tipo: TipoAgente, p: Vec3): boolean {
    return this.caminhoLivre(tipo, p, p);
  }

  /**
   * O caminho reto de a até b está livre para o agente? Pássaro: segmento
   * com margem = raio + folga. Pessoa: o mesmo, na altura dos pés e da cabeça.
   */
  caminhoLivre(tipo: TipoAgente, a: Vec3, b: Vec3, folga = 0.05): boolean {
    const f = FORMAS[tipo];
    if (tipo === 'passaro') return segmentoLivre(this.mundo, f.raio + folga, a, b, true);
    return [f.raio, f.alturaTotal - f.raio].every((h) =>
      segmentoLivre(this.mundo, f.raio, vec3(a.x, a.y, h), vec3(b.x, b.y, h), false),
    );
  }

  private pontoAleatorio(tipo: TipoAgente): Vec3 {
    const { min, max } = this.mundo.limites;
    const x = this.sortear(min.x + 0.3, max.x - 0.3);
    const y = this.sortear(min.y + 0.3, max.y - 0.3);
    const z = tipo === 'passaro' ? this.sortear(...Z_PASSARO) : min.z;
    return vec3(x, y, z);
  }

  private protegido(tipo: TipoAgente, p: Vec3, raio: number): boolean {
    return this.protegidos.some((q) =>
      tipo === 'pessoa' ? Math.hypot(p.x - q.x, p.y - q.y) < raio : distancia(p, q) < raio,
    );
  }

  /**
   * Cria um agente num ponto livre sorteado, longe de `longeDe` (o drone).
   * Devolve null se não achar lugar em 200 tentativas (mapa muito cheio).
   */
  adicionar(tipo: TipoAgente, longeDe: Vec3 | null): Agente | null {
    for (let n = 0; n < 200; n++) {
      const p = this.pontoAleatorio(tipo);
      if (!this.cabe(tipo, p) || this.protegido(tipo, p, ZONA_PROTEGIDA)) continue;
      if (longeDe && distancia(p, longeDe) < DISTANCIA_NASCIMENTO) continue;
      const a: Agente = {
        id: this.proximoId++,
        tipo,
        pos_W: p,
        vel_W: ZERO,
        destino_W: null,
        velPerna: 0,
        paradoAte: 0,
      };
      this.lista.push(a);
      return a;
    }
    return null;
  }

  /** Coloca um agente já pronto (ex.: a "surpresa", que nasce mirando o drone). */
  inserir(tipo: TipoAgente, pos_W: Vec3, destino_W: Vec3, vel: number): Agente {
    const a: Agente = {
      id: this.proximoId++,
      tipo,
      pos_W,
      vel_W: ZERO,
      destino_W,
      velPerna: vel,
      paradoAte: 0,
    };
    this.lista.push(a);
    return a;
  }

  /** Sorteia o próximo destino (até 30 tentativas; se não achar, fica parado 0,5 s). */
  private novoDestino(a: Agente): void {
    const d = this.dificuldade;
    for (let n = 0; n < 30; n++) {
      const p = this.pontoAleatorio(a.tipo);
      if (distancia(p, a.pos_W) < 1) continue;
      if (this.protegido(a.tipo, p, ZONA_PROTEGIDA)) continue;
      if (!this.caminhoLivre(a.tipo, a.pos_W, p)) continue;
      a.destino_W = p;
      a.velPerna = this.sortear(...(a.tipo === 'passaro' ? d.velPassaro : d.velPessoa));
      return;
    }
    a.destino_W = null;
    a.paradoAte = this.tempo + 0.5;
  }

  /** Avança todos os agentes `dt` segundos (movimento retilíneo uniforme por perna). */
  passo(dt: number): void {
    this.tempo += dt;
    for (const a of this.lista) {
      if (!a.destino_W) {
        a.vel_W = ZERO;
        if (this.tempo >= a.paradoAte) this.novoDestino(a);
        continue;
      }
      const falta = sub(a.destino_W, a.pos_W);
      const d = norma(falta);
      const passo = a.velPerna * dt;
      if (d <= passo) {
        // Chegou: às vezes para um pouco antes de escolher o próximo destino.
        a.pos_W = a.destino_W;
        a.destino_W = null;
        a.vel_W = ZERO;
        const dif = this.dificuldade;
        a.paradoAte = this.tempo + (this.rng() < dif.chanceParada ? this.rng() * dif.paradaMax : 0);
        continue;
      }
      a.vel_W = escala(falta, a.velPerna / d);
      a.pos_W = somaEscalada(a.pos_W, a.vel_W, dt);
    }
  }
}

/**
 * Cria os agentes de um nível para um cenário. O drone começa em `posDrone`;
 * largada e chegada ficam protegidas (nenhum agente nasce ou para nelas).
 */
export function gerarAgentes(
  cenario: Cenario,
  dificuldade: Dificuldade,
  seed: number,
  posDrone: Vec3,
): Agentes {
  const largada = cenario.mundo.centro(cenario.largada);
  const chegada = cenario.mundo.centro(cenario.chegada);
  const ag = new Agentes(cenario.mundo, dificuldade, seed, [largada, chegada]);
  for (let n = 0; n < dificuldade.pessoas; n++) ag.adicionar('pessoa', posDrone);
  for (let n = 0; n < dificuldade.passaros; n++) ag.adicionar('passaro', posDrone);
  return ag;
}
