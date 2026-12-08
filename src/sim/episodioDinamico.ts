import { criarRng } from '../core/rng';
import { distancia, escala, normalizar, somaEscalada, sub, vec3, type Vec3 } from '../core/vec3';
import { Rastreador, RASTREADOR_PADRAO, type ConfigRastreador } from '../perception/rastreador';
import {
  SensorAlcance,
  SENSOR_PADRAO,
  type ConfigSensor,
  type Deteccao,
} from '../perception/sensorAlcance';
import {
  capsulaAgente,
  DIFICULDADES,
  gerarAgentes,
  type Agente,
  type Agentes,
  type Dificuldade,
} from '../world/agentes';
import type { Cenario } from '../world/cenario';
import { distanciaPontoCapsula } from '../world/geometria';
import { estadoInicialCenario } from './navegacao';
import { NavegadorDinamico, type ConfigNavegador } from './navegadorDinamico';
import { Simulador3D } from './simulador3d';

/**
 * Um "episódio" da Fase 5: cenário + agentes + sensor + rastreador +
 * navegador, todos no mesmo relógio do simulador.
 *
 *   500 Hz  física do drone (e colisão drone × agentes)
 *   100 Hz  agentes andam
 *    20 Hz  sensor lê → rastreador atualiza → navegador decide
 *
 * Fluxo de informação (a regra da arquitetura):
 *
 *   agentes (mundo) ──► sensor ──► rastreador ──► navegador ──► simulador
 *          └──────────────► colisão (física) ◄──────────────────────┘
 *
 * Mesma seed + mesmo cenário + mesma dificuldade = mesmo episódio.
 */

export type ResultadoEpisodio =
  'voando' | 'chegou' | 'bateu-agente' | 'bateu-parede' | 'sem-caminho' | 'tempo-esgotado';

export interface ConfigEpisodio {
  dificuldade: Dificuldade;
  seed: number;
  sensor: ConfigSensor;
  rastreador: ConfigRastreador;
  navegador: Partial<ConfigNavegador>;
  /** desiste depois deste tempo simulado, s */
  tempoMax: number;
}

export const EPISODIO_PADRAO: ConfigEpisodio = {
  dificuldade: DIFICULDADES.medio,
  seed: 1,
  sensor: SENSOR_PADRAO,
  rastreador: RASTREADOR_PADRAO,
  navegador: {},
  tempoMax: 60,
};

const PASSOS_AGENTES = 5; // 500 / 5 = 100 Hz

export class EpisodioDinamico {
  readonly sim = new Simulador3D();
  readonly config: ConfigEpisodio;
  readonly agentes: Agentes;
  readonly sensor: SensorAlcance;
  readonly rastreador: Rastreador;
  readonly navegador: NavegadorDinamico;
  deteccoes: Deteccao[] = [];
  resultado: ResultadoEpisodio = 'voando';
  /** menor distância entre o drone e a superfície de um agente, m */
  folgaMinima = Infinity;
  surpresas = 0;
  private readonly passosSensor: number;
  private readonly rngSurpresa: () => number;

  constructor(
    readonly cenario: Cenario,
    config: Partial<ConfigEpisodio> = {},
  ) {
    this.config = { ...EPISODIO_PADRAO, ...config };
    const c = this.config;
    const margem = c.navegador.margem ?? 0.15;
    this.sim.mundo = cenario.mundo;
    this.sim.reiniciar(estadoInicialCenario(cenario, margem));
    this.agentes = gerarAgentes(cenario, c.dificuldade, c.seed, this.sim.estado.pos_W);
    this.sensor = new SensorAlcance({ ...c.sensor }, c.seed + 1000);
    this.rastreador = new Rastreador({ ...c.rastreador });
    this.passosSensor = Math.max(1, Math.round(1 / (this.sim.dt * c.sensor.frequencia)));
    this.rngSurpresa = criarRng(c.seed + 2000);
    // O drone só conhece o mapa estático (cópia do mundo, como na Fase 4).
    this.navegador = new NavegadorDinamico(
      this.sim,
      cenario.mundo.clonar(),
      cenario.chegada,
      c.navegador,
    );
    this.lerSensor();
    this.navegador.iniciar(cenario.mundo.centro(cenario.largada), this.rastreador.lista);
    if (this.navegador.estado === 'sem-caminho') this.resultado = 'sem-caminho';
  }

  get tempo(): number {
    return this.sim.tempo;
  }

  get terminou(): boolean {
    return this.resultado !== 'voando';
  }

  private lerSensor(): void {
    this.deteccoes = this.sensor.ler(
      this.sim.estado.pos_W,
      this.agentes.lista,
      this.sim.mundo,
      this.sim.tempo,
    );
    this.rastreador.atualizar(this.deteccoes, this.sim.tempo);
  }

  /** Um passo de física (2 ms), com agentes, sensor e navegador nas suas taxas. */
  passo(): void {
    if (this.terminou) return;
    const sim = this.sim;
    if (sim.passos % PASSOS_AGENTES === 0) this.agentes.passo(sim.dt * PASSOS_AGENTES);
    if (sim.passos % this.passosSensor === 0) {
      this.lerSensor();
      this.navegador.atualizar(this.rastreador.lista);
    }
    sim.passo();

    // Colisão com os agentes (física: usa o mundo verdadeiro).
    for (const a of this.agentes.lista) {
      const d = distanciaPontoCapsula(sim.estado.pos_W, capsulaAgente(a));
      this.folgaMinima = Math.min(this.folgaMinima, d);
      if (d < sim.raioColisao) sim.registrarColisao(null, a.id);
    }

    if (sim.colisao) this.resultado = sim.colisao.agente ? 'bateu-agente' : 'bateu-parede';
    else if (this.navegador.estado === 'chegou') this.resultado = 'chegou';
    else if (this.navegador.estado === 'sem-caminho') this.resultado = 'sem-caminho';
    else if (sim.tempo >= this.config.tempoMax) this.resultado = 'tempo-esgotado';
  }

  avancar(n: number): void {
    for (let i = 0; i < n && !this.terminou; i++) this.passo();
  }

  /** Roda até terminar (chegou, bateu, sem caminho ou tempo esgotado). */
  rodar(): ResultadoEpisodio {
    while (!this.terminou) this.passo();
    return this.resultado;
  }

  /**
   * "Gerar surpresa": um pássaro aparece a ~3 m e voa direto para onde o
   * drone vai estar daqui a ~2 s, atravessando o caminho dele. Tenta alguns
   * instantes de encontro e distâncias (em corredores e no meio de colunas,
   * 3 m em linha reta nem sempre cabem). Devolve o agente criado (ou null se
   * não achou lugar).
   */
  surpresa(velocidade = 1.5): Agente | null {
    const s = this.sim.estado;
    const seg = this.sim.trajetoria;
    /** Onde o drone vai estar daqui a `dt` s: pela trajetória planejada, se houver. */
    const futuroEm = (dt: number): Vec3 => {
      if (seg && seg.etapa === 'seguindo') {
        const tr = seg.trajetoria;
        return tr.derivada(Math.min(this.sim.tempo + dt - seg.t0, tr.duracao), 0);
      }
      return somaEscalada(s.pos_W, s.vel_W, Math.min(dt, 0.5));
    };
    for (const antecedencia of [2, 1.5, 2.5]) {
      const futuro = futuroEm(antecedencia);
      for (const fracao of [1, 0.75, 0.5]) {
        const dist = velocidade * antecedencia * fracao;
        for (let n = 0; n < 24; n++) {
          const ang = 2 * Math.PI * this.rngSurpresa();
          const dz = (this.rngSurpresa() - 0.5) * 0.8;
          const dir = normalizar(vec3(Math.cos(ang), Math.sin(ang), dz));
          const inicio = somaEscalada(futuro, dir, dist);
          // atravessa e segue mais 1 m do outro lado
          const fim = somaEscalada(futuro, dir, -1);
          if (inicio.z < 0.4 || fim.z < 0.4) continue;
          if (distancia(inicio, s.pos_W) < 1.2) continue;
          if (!this.agentes.caminhoLivre('passaro', inicio, fim, 0)) continue;
          this.surpresas++;
          // mais perto = mais devagar, para chegar ao ponto na hora certa
          const v = dist / antecedencia;
          const a = this.agentes.inserir('passaro', inicio, fim, v);
          a.vel_W = escala(normalizar(sub(fim, inicio)), v);
          return a;
        }
      }
    }
    return null;
  }
}

/** Distância de um ponto ao agente mais próximo (útil para testes e telemetria). */
export function distanciaAoAgenteMaisProximo(p: Vec3, agentes: readonly Agente[]): number {
  let d = Infinity;
  for (const a of agentes) d = Math.min(d, distanciaPontoCapsula(p, capsulaAgente(a)));
  return d;
}
