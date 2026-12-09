import { distancia } from '../core/vec3';
import { Lidar, LIDAR_PADRAO, type ConfigLidar, type Varredura } from '../perception/lidar';
import {
  MapaOcupacao,
  qualidadeMapa,
  type ConfigMapaOcupacao,
  type MudancaMapa,
  type QualidadeMapa,
} from '../perception/mapaOcupacao';
import { LIMITES_TRAJETORIA_PADRAO } from '../planning/limitesTrajetoria';
import type { Cenario } from '../world/cenario';
import { estadoInicialCenario } from './navegacao';
import { NavegadorDinamico, type ConfigNavegador } from './navegadorDinamico';
import { Simulador3D } from './simulador3d';

/**
 * Um "episódio" da Fase 6: o drone atravessa um cenário que NÃO conhece.
 *
 *   500 Hz  física do drone (colisão com o mundo verdadeiro)
 *    20 Hz  navegador decide (mesmo da Fase 5)
 *    10 Hz  LIDAR varre → mapa de ocupação integra → avisa o navegador
 *
 * Fluxo de informação:
 *
 *   mundo ──► LIDAR ──► mapa de ocupação (log-odds) ──► mapa binário ──► navegador
 *     └────────────────────► colisão (física) ◄───────────────────────────┘
 *
 * O mapa de crença começa VAZIO (tudo desconhecido = livre, ADR-025). O
 * navegador é o da Fase 5, com o mapa binário no lugar do "mapa estático":
 * a grade é a mesma instância, atualizada no lugar a cada varredura.
 */

export type ResultadoExploracao =
  'voando' | 'chegou' | 'bateu-parede' | 'sem-caminho' | 'tempo-esgotado';

export interface ConfigExploracao {
  lidar: ConfigLidar;
  mapa: Partial<ConfigMapaOcupacao>;
  navegador: Partial<ConfigNavegador>;
  /** seed do ruído do LIDAR */
  seed: number;
  /** desiste depois deste tempo simulado, s */
  tempoMax: number;
}

/**
 * Limites de voo da exploração: os da Fase 4, com velocidade máxima de
 * 2 m/s. A 2 m/s e 5 m/s² o drone para em 0,4 m, bem dentro do alcance do
 * LIDAR; a 3 m/s ele às vezes descobre uma parede atrás de uma quina tarde
 * demais (ver docs/fase6-lidar.md, seção 5).
 */
export const LIMITES_EXPLORACAO = { ...LIMITES_TRAJETORIA_PADRAO, vMax: 2 };

/** Margem da exploração: a mesma das Fases 3 a 5 (ADR-016). */
export const MARGEM_EXPLORACAO = 0.15;

export const EXPLORACAO_PADRAO: ConfigExploracao = {
  lidar: LIDAR_PADRAO,
  mapa: {},
  navegador: { limites: LIMITES_EXPLORACAO, margem: MARGEM_EXPLORACAO },
  seed: 1,
  tempoMax: 90,
};

const FREQ_NAVEGADOR = 20;

export class EpisodioExploracao {
  readonly sim = new Simulador3D();
  readonly config: ConfigExploracao;
  readonly lidar: Lidar;
  readonly mapa: MapaOcupacao;
  readonly navegador: NavegadorDinamico;
  resultado: ResultadoExploracao = 'voando';
  ultimaVarredura: Varredura | null = null;
  ultimaMudanca: MudancaMapa | null = null;
  /** total de paredes descobertas (células que viraram ocupadas) */
  paredesNovas = 0;
  /** distância voada, m */
  distanciaVoada = 0;
  /** CPU gasta no LIDAR + mapa, ms (soma) */
  msPercepcao = 0;
  private readonly passosLidar: number;
  private readonly passosNavegador: number;
  private ultimaPos;

  constructor(
    readonly cenario: Cenario,
    config: Partial<ConfigExploracao> = {},
  ) {
    this.config = { ...EXPLORACAO_PADRAO, ...config };
    const c = this.config;
    const margem = c.navegador.margem ?? MARGEM_EXPLORACAO;
    this.sim.mundo = cenario.mundo;
    this.sim.reiniciar(estadoInicialCenario(cenario, margem));
    this.ultimaPos = this.sim.estado.pos_W;
    this.lidar = new Lidar({ ...c.lidar }, c.seed);
    this.mapa = new MapaOcupacao(cenario.mundo, c.mapa);
    this.passosLidar = Math.max(1, Math.round(1 / (this.sim.dt * c.lidar.frequencia)));
    this.passosNavegador = Math.max(1, Math.round(1 / (this.sim.dt * FREQ_NAVEGADOR)));
    const g = this.mapa.grade;
    this.navegador = new NavegadorDinamico(this.sim, g, cenario.chegada, {
      ...EXPLORACAO_PADRAO.navegador,
      // Só entra onde o LIDAR já viu livre (ADR-025). Fora da grade não conta.
      conhecidoLivre: (p) => {
        const cel = g.celulaDe(p);
        return (
          g.dentro(cel.i, cel.j, cel.k) &&
          this.mapa.estado(g.indice(cel.i, cel.j, cel.k)) === 'livre'
        );
      },
      ...c.navegador,
    });
    // Uma varredura parado, antes do primeiro plano.
    this.varrer();
    this.navegador.iniciar(cenario.mundo.centro(cenario.largada));
    if (this.navegador.estado === 'sem-caminho') this.resultado = 'sem-caminho';
  }

  get tempo(): number {
    return this.sim.tempo;
  }

  get terminou(): boolean {
    return this.resultado !== 'voando';
  }

  private varrer(): void {
    const t0 = performance.now();
    const s = this.sim.estado;
    const v = this.lidar.varrer(s.pos_W, s.q_WB, this.sim.mundo!, this.sim.tempo);
    const m = this.mapa.integrar(v);
    this.msPercepcao += performance.now() - t0;
    this.ultimaVarredura = v;
    this.ultimaMudanca = m;
    this.paredesNovas += m.novasOcupadas.length;
    if (m.novasOcupadas.length > 0) this.navegador.mapaMudou();
  }

  /** Um passo de física (2 ms), com LIDAR e navegador nas suas taxas. */
  passo(): void {
    if (this.terminou) return;
    const sim = this.sim;
    if (sim.passos % this.passosLidar === 0) this.varrer();
    if (sim.passos % this.passosNavegador === 0) this.navegador.atualizar([]);
    sim.passo();
    const p = sim.estado.pos_W;
    this.distanciaVoada += distancia(p, this.ultimaPos);
    this.ultimaPos = p;

    if (sim.colisao) this.resultado = 'bateu-parede';
    else if (this.navegador.estado === 'chegou') this.resultado = 'chegou';
    else if (this.navegador.estado === 'sem-caminho') this.resultado = 'sem-caminho';
    else if (sim.tempo >= this.config.tempoMax) this.resultado = 'tempo-esgotado';
  }

  avancar(n: number): void {
    for (let i = 0; i < n && !this.terminou; i++) this.passo();
  }

  rodar(): ResultadoExploracao {
    while (!this.terminou) this.passo();
    return this.resultado;
  }

  /** Compara o mapa construído com o mundo verdadeiro. */
  qualidade(): QualidadeMapa {
    return qualidadeMapa(this.mapa, this.cenario.mundo);
  }
}
