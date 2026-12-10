import { distancia, type Vec3 } from '../core/vec3';
import { distanciaPontoCaixa } from '../world/geometria';
import { CENARIOS_DIRECAO, CENARIOS_PRONTOS, type Cenario } from '../world/cenario';
import { DIFICULDADES } from '../world/agentes';
import type { GradeVoxels } from '../world/gradeVoxels';
import { EpisodioDinamico } from './episodioDinamico';
import { EpisodioDirecao } from './episodioDirecao';
import { EpisodioExploracao } from './episodioExploracao';
import { iniciarVooSuave } from './navegacao';
import type { NavegadorDinamico } from './navegadorDinamico';
import { Simulador3D } from './simulador3d';

/**
 * Modo benchmark (Fase 7, seção 9 do escopo): roda as quatro "missões" do
 * simulador em vários cenários e seeds, sem desenhar nada, e mede o mesmo
 * conjunto de métricas em todas:
 *
 *   sucesso            chegou ao destino sem bater
 *   tempo              tempo simulado até chegar, s
 *   comprimento        distância voada, m
 *   folga de parede    menor distância do centro do drone a um voxel ocupado, m
 *   folga de agente    menor distância à superfície de um pássaro/pessoa, m (só Fase 5)
 *   colisões           bateu em parede ou agente
 *   replanejamentos    quantas vezes o navegador trocou de trajetória em voo
 *   cômputo            CPU gasta no planejador (A* + trajetória), ms
 *
 * Tudo é determinístico: mesma suíte + cenário + seed = mesmo número, exceto
 * o tempo de cômputo, que depende da máquina.
 */

export type NomeSuite = 'conhecido' | 'dinamico' | 'desconhecido' | 'direcao' | 'bug';

export const SUITES: Record<NomeSuite, { titulo: string; fase: string; usaSeed: boolean }> = {
  conhecido: { titulo: 'Mapa conhecido, trajetória suave', fase: '4', usaSeed: false },
  dinamico: { titulo: 'Obstáculos dinâmicos (médio)', fase: '5', usaSeed: true },
  desconhecido: { titulo: 'Mapa desconhecido, LIDAR', fase: '6', usaSeed: true },
  direcao: { titulo: 'Só a direção, meta virtual', fase: '6b', usaSeed: true },
  bug: { titulo: 'Só a direção, Bug de bússola', fase: '6b', usaSeed: true },
};

/** Cenários de cada suíte (as fases 6b usam também os dois cenários de beco). */
export function cenariosDaSuite(s: NomeSuite): Record<string, () => Cenario> {
  return s === 'direcao' || s === 'bug' ? CENARIOS_DIRECAO : CENARIOS_PRONTOS;
}

export interface MetricasEpisodio {
  suite: NomeSuite;
  cenario: string;
  seed: number;
  resultado: string;
  chegou: boolean;
  tempo: number;
  comprimento: number;
  folgaParede: number;
  folgaAgente: number;
  colidiu: boolean;
  replanejamentos: number;
  planejamentos: number;
  msPlanejamento: number;
}

/** O que o medidor precisa de um episódio (as três classes de episódio já têm isso). */
interface EpisodioMedivel {
  readonly sim: Simulador3D;
  readonly resultado: string;
  readonly terminou: boolean;
  passo(): void;
}

/** Perturbações do ensaio de robustez (o controlador não sabe delas). */
export interface Perturbacao {
  /** massa real / massa que o controlador acredita */
  fatorMassa: number;
  /** vento constante no mundo, m/s */
  vento_W: Vec3;
}

/** Fase 4 como episódio: mapa conhecido, uma trajetória, sem agentes. */
export class EpisodioConhecido implements EpisodioMedivel {
  readonly sim = new Simulador3D();
  resultado = 'voando';
  readonly msPlanejamento: number;
  /** erro de seguimento |p − p_ref| enquanto segue a trajetória: soma dos quadrados, máximo, amostras */
  erroQuad = 0;
  erroMax = 0;
  amostrasErro = 0;
  private readonly chegada_W: Vec3;

  constructor(
    readonly cenario: Cenario,
    readonly tempoMax = 60,
    perturbacao?: Perturbacao,
  ) {
    if (perturbacao) {
      const p = this.sim.config.parametros;
      this.sim.config.parametros = { ...p, massa: p.massa * perturbacao.fatorMassa };
      this.sim.vento_W = perturbacao.vento_W;
    }
    const t0 = performance.now();
    const voo = iniciarVooSuave(this.sim, cenario);
    this.msPlanejamento = performance.now() - t0;
    this.chegada_W = cenario.mundo.centro(cenario.chegada);
    if (!voo.trajetoria) this.resultado = 'sem-caminho';
  }

  get terminou(): boolean {
    return this.resultado !== 'voando';
  }

  passo(): void {
    if (this.terminou) return;
    const sim = this.sim;
    sim.passo();
    if (sim.trajetoria?.etapa === 'seguindo') {
      const e = distancia(sim.estado.pos_W, sim.referenciaAtual.pos_W);
      this.erroQuad += e * e;
      this.erroMax = Math.max(this.erroMax, e);
      this.amostrasErro++;
    }
    if (sim.colisao) this.resultado = 'bateu-parede';
    else if (sim.trajetoria?.terminou && distancia(sim.estado.pos_W, this.chegada_W) < 0.3)
      this.resultado = 'chegou';
    else if (sim.tempo >= this.tempoMax) this.resultado = 'tempo-esgotado';
  }
}

/**
 * Menor distância de `p` a um voxel ocupado de `grade`, procurando só até
 * `raio` (acima disso devolve `raio`). O chão não conta: ele não é voxel.
 */
export const RAIO_FOLGA = 1.5;

export function folgaParede(grade: GradeVoxels, p: Vec3, raio = RAIO_FOLGA): number {
  const c = grade.celulaDe(p);
  const n = Math.ceil(raio / grade.resolucao);
  let d = raio;
  for (let k = c.k - n; k <= c.k + n; k++)
    for (let j = c.j - n; j <= c.j + n; j++)
      for (let i = c.i - n; i <= c.i + n; i++) {
        if (!grade.dentro(i, j, k) || !grade.ocupado(i, j, k)) continue;
        d = Math.min(d, distanciaPontoCaixa(p, grade.caixa({ i, j, k })));
      }
  return d;
}

/** Taxa de amostragem da folga: a cada 10 passos de física (50 Hz). */
const PASSOS_FOLGA = 10;

/** Cria o episódio de uma suíte. */
export function criarEpisodio(
  suite: NomeSuite,
  cenario: Cenario,
  seed: number,
): EpisodioMedivel & { navegador?: NavegadorDinamico | null } {
  switch (suite) {
    case 'conhecido':
      return new EpisodioConhecido(cenario);
    case 'dinamico':
      return new EpisodioDinamico(cenario, { seed, dificuldade: DIFICULDADES.medio });
    case 'desconhecido':
      return new EpisodioExploracao(cenario, { seed });
    case 'direcao':
      return new EpisodioDirecao(cenario, { seed, algoritmo: 'mapa' });
    case 'bug':
      return new EpisodioDirecao(cenario, { seed, algoritmo: 'bug' });
  }
}

/** Roda um episódio até o fim, medindo tudo. */
export function medirEpisodio(
  suite: NomeSuite,
  nomeCenario: string,
  seed: number,
): MetricasEpisodio {
  const fabrica = cenariosDaSuite(suite)[nomeCenario];
  if (!fabrica) throw new Error(`cenário desconhecido: ${nomeCenario}`);
  const cenario = fabrica();
  const ep = criarEpisodio(suite, cenario, seed);
  const sim = ep.sim;
  const mundo = cenario.mundo;
  let comprimento = 0;
  let folga = folgaParede(mundo, sim.estado.pos_W);
  let ultima = sim.estado.pos_W;
  while (!ep.terminou) {
    ep.passo();
    const p = sim.estado.pos_W;
    comprimento += distancia(p, ultima);
    ultima = p;
    if (sim.passos % PASSOS_FOLGA === 0) folga = Math.min(folga, folgaParede(mundo, p));
  }
  folga = Math.min(folga, folgaParede(mundo, sim.estado.pos_W));
  const nav = ep.navegador ?? null;
  return {
    suite,
    cenario: nomeCenario,
    seed,
    resultado: ep.resultado,
    chegou: ep.resultado === 'chegou',
    tempo: sim.tempo,
    comprimento,
    folgaParede: folga,
    folgaAgente: ep instanceof EpisodioDinamico ? ep.folgaMinima : NaN,
    colidiu: sim.colisao !== null,
    replanejamentos: nav?.replanejamentos ?? 0,
    planejamentos: nav?.planejamentos ?? (ep instanceof EpisodioConhecido ? 1 : 0),
    msPlanejamento:
      nav?.msPlanejamento ?? (ep instanceof EpisodioConhecido ? ep.msPlanejamento : 0),
  };
}

/** Resumo de N episódios de uma suíte num cenário. */
export interface ResumoBenchmark {
  suite: NomeSuite;
  cenario: string;
  n: number;
  sucessos: number;
  colisoes: number;
  /** médias só dos episódios que chegaram */
  tempoMedio: number;
  comprimentoMedio: number;
  /** pior caso entre todos os episódios */
  folgaParedeMin: number;
  folgaAgenteMin: number;
  replanejamentosMedio: number;
  /** CPU média de UMA chamada do planejador, ms */
  msPorPlanejamento: number;
  /** episódios que não chegaram: "seed 3: bateu-agente" */
  falhas: string[];
}

const media = (xs: readonly number[]): number =>
  xs.length ? xs.reduce((s, x) => s + x, 0) / xs.length : NaN;

export function resumir(eps: readonly MetricasEpisodio[]): ResumoBenchmark {
  const primeiro = eps[0];
  if (!primeiro) throw new Error('resumir: lista vazia');
  const ok = eps.filter((e) => e.chegou);
  const planej = eps.reduce((s, e) => s + e.planejamentos, 0);
  const ms = eps.reduce((s, e) => s + e.msPlanejamento, 0);
  return {
    suite: primeiro.suite,
    cenario: primeiro.cenario,
    n: eps.length,
    sucessos: ok.length,
    colisoes: eps.filter((e) => e.colidiu).length,
    tempoMedio: media(ok.map((e) => e.tempo)),
    comprimentoMedio: media(ok.map((e) => e.comprimento)),
    folgaParedeMin: Math.min(...eps.map((e) => e.folgaParede)),
    folgaAgenteMin: Math.min(
      ...eps.map((e) => (Number.isNaN(e.folgaAgente) ? Infinity : e.folgaAgente)),
    ),
    replanejamentosMedio: media(eps.map((e) => e.replanejamentos)),
    msPorPlanejamento: planej ? ms / planej : NaN,
    falhas: eps.filter((e) => !e.chegou).map((e) => `seed ${e.seed}: ${e.resultado}`),
  };
}

/** Uma tarefa do benchmark: uma suíte num cenário, com N seeds. */
export interface TarefaBenchmark {
  suite: NomeSuite;
  cenario: string;
  seeds: number[];
}

/** Todas as tarefas: cada suíte em cada cenário dela, seeds 1…n (1 só se a suíte não usa seed). */
export function tarefasBenchmark(
  n: number,
  suites: readonly NomeSuite[] = Object.keys(SUITES) as NomeSuite[],
): TarefaBenchmark[] {
  const tarefas: TarefaBenchmark[] = [];
  for (const suite of suites) {
    const seeds = SUITES[suite].usaSeed ? Array.from({ length: n }, (_, i) => i + 1) : [1];
    for (const cenario of Object.keys(cenariosDaSuite(suite)))
      tarefas.push({ suite, cenario, seeds });
  }
  return tarefas;
}

// ------------------------------------------------------------ relatório

const f = (x: number, casas = 1): string =>
  Number.isFinite(x) ? x.toFixed(casas).replace('.', ',') : '–';

/** Cabeçalho e linhas da tabela de navegação (para Markdown e HTML). */
export const COLUNAS_NAVEGACAO = [
  'Suíte',
  'Cenário',
  'Sucesso',
  'Tempo (s)',
  'Caminho (m)',
  'Folga parede (m)',
  'Folga agente (m)',
  'Colisões',
  'Replanej.',
  'ms/plano',
] as const;

export function linhaNavegacao(r: ResumoBenchmark): string[] {
  return [
    `${SUITES[r.suite].titulo} (F${SUITES[r.suite].fase})`,
    r.cenario,
    `${r.sucessos}/${r.n}`,
    f(r.tempoMedio),
    f(r.comprimentoMedio),
    r.folgaParedeMin >= RAIO_FOLGA ? `≥ ${f(RAIO_FOLGA)}` : f(r.folgaParedeMin, 2),
    Number.isFinite(r.folgaAgenteMin) ? f(r.folgaAgenteMin, 2) : '–',
    String(r.colisoes),
    f(r.replanejamentosMedio),
    f(r.msPorPlanejamento),
  ];
}

export function tabelaMarkdown(cabecalho: readonly string[], linhas: readonly string[][]): string {
  const l = (cs: readonly string[]) => `| ${cs.join(' | ')} |`;
  return [l(cabecalho), l(cabecalho.map(() => '---')), ...linhas.map(l)].join('\n');
}
