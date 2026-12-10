import { distancia, norma, normalizar, somaEscalada, sub, vec3, type Vec3 } from '../core/vec3';
import { guinada } from '../core/quat';
import { Bussola, BUSSOLA_PADRAO, type ConfigBussola } from '../perception/bussola';
import {
  Lidar,
  LIDAR_PADRAO,
  pontoDoFeixe,
  type ConfigLidar,
  type Varredura,
} from '../perception/lidar';
import { MapaOcupacao, qualidadeMapa, type QualidadeMapa } from '../perception/mapaOcupacao';
import { BUG_PADRAO, livreNaDirecao, PilotoBug, type ConfigBug } from '../planning/bug';
import { inflar } from '../planning/inflacao';
import {
  campoDeCustos,
  melhorFronteira,
  metaNaDirecao,
  OPCOES_META_PADRAO,
  type MetaVirtual,
  type OpcoesMetaDirecao,
} from '../planning/metaDirecao';
import type { Cenario } from '../world/cenario';
import type { Indice3 } from '../world/gradeVoxels';
import { LIMITES_EXPLORACAO, MARGEM_EXPLORACAO } from './episodioExploracao';
import { estadoInicialCenario, limitesControleParaTrajetoria } from './navegacao';
import { NavegadorDinamico, type ConfigNavegador } from './navegadorDinamico';
import { Simulador3D } from './simulador3d';

/**
 * Episódio da fase extra: o drone tem LIDAR e uma bússola que aponta para o
 * destino (só a direção, D15). Não conhece o mapa nem a distância.
 *
 *   500 Hz  física
 *    20 Hz  navegador (mapa) ou piloto Bug
 *    10 Hz  LIDAR → mapa de ocupação; procura o marcador do destino (D16)
 *     2 Hz  escolhe a meta virtual (só no algoritmo 'mapa', D17)
 *
 * Dois algoritmos:
 *
 *   'mapa'  o navegador da Fase 6 (A* + minimum snap, desconhecido = livre)
 *           voa até uma META VIRTUAL: o ponto alcançável mais distante ao
 *           longo da direção, ou a melhor fronteira se a direção estiver
 *           fechada (planning/metaDirecao.ts).
 *   'bug'   piloto reativo sem mapa (planning/bug.ts), em altura fixa.
 *
 * Nos dois, quando o marcador do destino aparece (a menos de 6 m e à
 * vista), o drone passa a saber onde ele está e vai direto: o 'mapa' troca
 * a meta virtual pelo destino; o 'bug' voa em linha reta (está à vista).
 */

export type AlgoritmoDirecao = 'mapa' | 'bug';

export type ResultadoDirecao =
  'voando' | 'chegou' | 'bateu-parede' | 'sem-caminho' | 'tempo-esgotado';

/** Fase do voo: explorando (só a direção) ou indo ao destino (marcador visto). */
export type FaseVoo = 'explorando' | 'final';

export interface ConfigDirecao {
  algoritmo: AlgoritmoDirecao;
  lidar: ConfigLidar;
  bussola: ConfigBussola;
  meta: OpcoesMetaDirecao;
  bug: ConfigBug;
  navegador: Partial<ConfigNavegador>;
  seed: number;
  tempoMax: number;
  /** a meta nova precisa estar a mais que isto da atual para trocar, m */
  histerese: number;
  /** ...e custar menos que esta fração do caminho até a atual */
  fatorTroca: number;
}

export const DIRECAO_PADRAO: ConfigDirecao = {
  algoritmo: 'mapa',
  lidar: LIDAR_PADRAO,
  bussola: BUSSOLA_PADRAO,
  meta: OPCOES_META_PADRAO,
  bug: BUG_PADRAO,
  navegador: { limites: LIMITES_EXPLORACAO, margem: MARGEM_EXPLORACAO },
  seed: 1,
  tempoMax: 120,
  histerese: 1,
  fatorTroca: 0.7,
};

const FREQ_CONTROLE = 20;
const FREQ_META = 2;
/** feixes com |dir.z| abaixo disto contam como "horizontais" para o Bug */
const Z_HORIZONTAL = 0.06;

export class EpisodioDirecao {
  readonly sim = new Simulador3D();
  readonly config: ConfigDirecao;
  readonly lidar: Lidar;
  readonly mapa: MapaOcupacao;
  readonly bussola: Bussola;
  readonly navegador: NavegadorDinamico | null = null;
  readonly bug: PilotoBug | null = null;
  resultado: ResultadoDirecao = 'voando';
  fase: FaseVoo = 'explorando';
  meta: MetaVirtual = { tipo: 'nenhuma', celula: null, distancia: 0, custo: Infinity };
  /** quantas vezes a meta virtual mudou */
  trocasDeMeta = 0;
  /** quantas metas foram fronteiras */
  metasFronteira = 0;
  /** tempo em que o marcador apareceu, s */
  tempoMarcador: number | null = null;
  ultimaVarredura: Varredura | null = null;
  /** direção da bússola na última leitura */
  direcao_W: Vec3 = vec3(1, 0, 0);
  distanciaVoada = 0;
  /** rastro para desenhar: uma posição a cada 0,1 s */
  readonly rastro: Vec3[] = [];
  private readonly destino_W: Vec3;
  private readonly passosLidar: number;
  private readonly passosControle: number;
  private readonly passosMeta: number;
  private readonly excluidas = new Set<number>();
  private ultimaPos: Vec3;
  private readonly zVoo: number;
  private decolado = false;

  constructor(
    readonly cenario: Cenario,
    config: Partial<ConfigDirecao> = {},
  ) {
    this.config = { ...DIRECAO_PADRAO, ...config };
    const c = this.config;
    const margem = c.navegador.margem ?? MARGEM_EXPLORACAO;
    this.sim.mundo = cenario.mundo;
    this.sim.reiniciar(estadoInicialCenario(cenario, margem));
    this.ultimaPos = this.sim.estado.pos_W;
    this.destino_W = cenario.mundo.centro(cenario.chegada);
    this.zVoo = cenario.mundo.centro(cenario.largada).z;
    this.lidar = new Lidar({ ...c.lidar }, c.seed);
    this.mapa = new MapaOcupacao(cenario.mundo);
    this.bussola = new Bussola(this.destino_W, c.bussola, c.seed);
    this.passosLidar = Math.max(1, Math.round(1 / (this.sim.dt * c.lidar.frequencia)));
    this.passosControle = Math.max(1, Math.round(1 / (this.sim.dt * FREQ_CONTROLE)));
    this.passosMeta = Math.max(1, Math.round(1 / (this.sim.dt * FREQ_META)));
    this.varrer();

    if (c.algoritmo === 'bug') {
      this.bug = new PilotoBug(c.bug);
      const l = { ...LIMITES_EXPLORACAO, vMax: Math.max(c.bug.vMax, 1) };
      this.sim.controle.limites = limitesControleParaTrajetoria(l);
      this.sim.alvo = { pos_W: cenario.mundo.centro(cenario.largada), psi: 0 };
      this.sim.mudarModo('posicao');
      return;
    }

    const g = this.mapa.grade;
    const largada_W = cenario.mundo.centro(cenario.largada);
    this.escolherMeta(largada_W);
    const alvo = this.meta.celula ?? cenario.largada;
    this.navegador = new NavegadorDinamico(this.sim, g, alvo, {
      ...DIRECAO_PADRAO.navegador,
      conhecidoLivre: (p) => {
        const cel = g.celulaDe(p);
        return (
          g.dentro(cel.i, cel.j, cel.k) &&
          this.mapa.estado(g.indice(cel.i, cel.j, cel.k)) === 'livre'
        );
      },
      ...c.navegador,
    });
    this.navegador.iniciar(largada_W);
    if (this.navegador.estado === 'sem-caminho') this.resultado = 'sem-caminho';
  }

  get tempo(): number {
    return this.sim.tempo;
  }

  get terminou(): boolean {
    return this.resultado !== 'voando';
  }

  /** Onde o destino está, se o drone já sabe (marcador visto). */
  get destinoConhecido(): Vec3 | null {
    return this.fase === 'final' ? this.destino_W : null;
  }

  private get margem(): number {
    return this.config.navegador.margem ?? MARGEM_EXPLORACAO;
  }

  private varrer(): void {
    const s = this.sim.estado;
    const v = this.lidar.varrer(s.pos_W, s.q_WB, this.sim.mundo!, this.sim.tempo);
    const m = this.mapa.integrar(v);
    this.ultimaVarredura = v;
    this.direcao_W = this.bussola.direcao(s.pos_W);
    if (m.novasOcupadas.length > 0) this.navegador?.mapaMudou();
    if (this.fase === 'explorando' && this.bussola.marcador(s.pos_W, this.sim.mundo!)) {
      this.fase = 'final';
      this.tempoMarcador = this.sim.tempo;
      if (this.navegador) {
        this.navegador.trocarChegada(this.mapa.grade.celulaDe(this.destino_W));
        this.meta = {
          tipo: 'nenhuma',
          celula: this.navegador.chegada,
          distancia: 0,
          custo: 0,
        };
      }
    }
  }

  /**
   * Escolhe a meta virtual a partir de `pos_W` (D17). Devolve true se mudou.
   * Mantém a atual se a nova estiver a menos de `histerese` dela e a atual
   * ainda for alcançável: evita replanejar a cada leitura da bússola.
   */
  private escolherMeta(pos_W: Vec3): boolean {
    const g = this.mapa.grade;
    const cspace = inflar(g, this.margem, true);
    let largada = g.celulaDe(pos_W);
    if (!g.dentro(largada.i, largada.j, largada.k)) return false;
    // Encostado numa parede, a célula do drone pode cair na margem: usa a
    // vizinha livre mais perto (o navegador faz o mesmo).
    if (cspace.ocupado(largada.i, largada.j, largada.k)) {
      const v = vizinhaLivre(cspace, largada);
      if (!v) return false;
      largada = v;
    }
    const custos = campoDeCustos(cspace, largada);
    const dir = this.direcao_W;
    const estado = (n: number) => this.mapa.estado(n);
    // O raio da meta é HORIZONTAL (só o azimute), num nível de altura: o
    // do drone, um acima ou um abaixo se a elevação passar de 5° (meio voxel a 6 m). Com o
    // raio 3D, o trecho depois do destino sobe ou desce até o chão ou o
    // teto, e o drone ficava subindo e descendo atrás de metas tortas.
    const nz = g.dims.nz;
    const elev = Math.asin(Math.max(-1, Math.min(1, dir.z)));
    const passoK = elev > 5 * (Math.PI / 180) ? 1 : elev < -5 * (Math.PI / 180) ? -1 : 0;
    const kMeta = Math.max(1, Math.min(nz - 2, largada.k + passoK));
    const origemRaio = vec3(pos_W.x, pos_W.y, g.centro({ i: 0, j: 0, k: kMeta }).z);
    const horiz = normalizar(vec3(dir.x, dir.y, 0), vec3(1, 0, 0));
    let nova = metaNaDirecao(cspace, custos, origemRaio, horiz);
    // A meta na direção só serve se estiver longe e ainda não tiver sido
    // vista livre: senão o que vem depois dela na direção já é parede
    // conhecida (beco) e ir até lá não ensina nada.
    const util =
      nova.celula !== null &&
      nova.distancia >= this.config.meta.distanciaMinima &&
      estado(g.indice(nova.celula.i, nova.celula.j, nova.celula.k)) !== 'livre' &&
      !this.excluidas.has(g.indice(nova.celula.i, nova.celula.j, nova.celula.k));
    if (!util) {
      // Fronteiras só no nível da meta e nos vizinhos dele.
      nova = melhorFronteira(
        cspace,
        custos,
        origemRaio,
        horiz,
        (n) => estado(n) === 'livre',
        (n) => estado(n) === 'desconhecida',
        this.config.meta,
        this.excluidas,
        Math.max(1, kMeta - 1),
        Math.min(nz - 2, kMeta + 1),
      );
    }
    if (!nova.celula) return false;
    const atual = this.meta.celula;
    if (atual) {
      const nAtual = g.indice(atual.i, atual.j, atual.k);
      if (nAtual === g.indice(nova.celula.i, nova.celula.j, nova.celula.k)) return false;
      // Compromisso: perto do destino a direção gira rápido e a meta nova
      // pode cair do outro lado de um obstáculo a cada leitura; trocar toda
      // hora faz o drone ir e voltar. A meta atual fica enquanto ainda
      // serve (alcançável, ainda não vista livre ou, se fronteira, ainda
      // com vizinha desconhecida) e a nova não for bem mais barata.
      const custoAtual = custos[nAtual]! * g.resolucao;
      const aindaServe =
        Number.isFinite(custoAtual) &&
        !this.excluidas.has(nAtual) &&
        (this.meta.tipo === 'fronteira'
          ? nova.tipo === 'fronteira' && this.ehFronteira(atual)
          : estado(nAtual) !== 'livre');
      const pertoDaAtual =
        distancia(g.centro(atual), g.centro(nova.celula)) < this.config.histerese;
      const muitoMaisBarata = nova.custo < this.config.fatorTroca * custoAtual;
      if (aindaServe && (pertoDaAtual || !muitoMaisBarata)) return false;
    }
    this.meta = nova;
    this.trocasDeMeta++;
    if (nova.tipo === 'fronteira') this.metasFronteira++;
    return true;
  }

  /** A célula ainda tem vizinha de lado desconhecida? */
  private ehFronteira(c: Indice3): boolean {
    const g = this.mapa.grade;
    return [
      [1, 0],
      [-1, 0],
      [0, 1],
      [0, -1],
    ].some(([a, b]) => {
      const i = c.i + a!;
      const j = c.j + b!;
      return g.dentro(i, j, c.k) && this.mapa.estado(g.indice(i, j, c.k)) === 'desconhecida';
    });
  }

  private passoMapa(): void {
    const nav = this.navegador!;
    const sim = this.sim;
    if (this.fase === 'explorando') {
      const chegouNaMeta = nav.estado === 'chegou';
      const semCaminho = nav.estado === 'sem-caminho';
      if (semCaminho && this.meta.celula) {
        const c = this.meta.celula;
        this.excluidas.add(this.mapa.grade.indice(c.i, c.j, c.k));
      }
      if (chegouNaMeta || semCaminho || sim.passos % this.passosMeta === 0) {
        // Chegou na meta virtual e o destino não apareceu: a meta atual já
        // não serve (estamos em cima dela).
        if (chegouNaMeta && this.meta.celula) {
          const c = this.meta.celula;
          this.excluidas.add(this.mapa.grade.indice(c.i, c.j, c.k));
        }
        const mudou = this.escolherMeta(sim.estado.pos_W);
        if (mudou && this.meta.celula) nav.trocarChegada(this.meta.celula);
        else if (chegouNaMeta || semCaminho) {
          this.resultado = 'sem-caminho';
          return;
        }
      }
    }
    if (sim.passos % this.passosControle === 0) nav.atualizar([]);
  }

  private passoBug(): void {
    const sim = this.sim;
    if (sim.passos % this.passosControle !== 0) return;
    const s = sim.estado;
    const psi = sim.alvo.psi;
    if (!this.decolado) {
      if (Math.abs(s.pos_W.z - this.zVoo) < 0.1) this.decolado = true;
      else return;
    }
    let v: Vec3;
    const pontos = this.pontosHorizontais();
    if (this.fase === 'final') {
      // Marcador à vista: em linha reta, freando perto, se o corredor até o
      // destino estiver livre; senão continua contornando (só que agora
      // com a direção exata).
      const ate = sub(this.destino_W, s.pos_W);
      const d = norma(ate);
      const h = { x: ate.x / Math.max(d, 1e-9), y: ate.y / Math.max(d, 1e-9) };
      const livre = livreNaDirecao(s.pos_W, h, pontos, this.config.bug.meiaLargura);
      if (livre > d + 0.1) {
        const vel = Math.min(this.config.bug.vMax, 1.2 * d);
        v = d > 1e-6 ? somaEscalada(vec3(0, 0, 0), ate, vel / d) : vec3(0, 0, 0);
      } else v = this.bug!.decidir(s.pos_W, this.direcao_W, pontos);
    } else {
      v = this.bug!.decidir(s.pos_W, this.direcao_W, pontos);
    }
    const p = somaEscalada(s.pos_W, v, 0.1);
    sim.alvo = {
      pos_W: this.fase === 'final' ? p : vec3(p.x, p.y, this.zVoo),
      vel_W: v,
      psi: psi ?? guinada(s.q_WB),
    };
  }

  /** Pontos de parede da varredura atual, perto do plano horizontal do drone. */
  pontosHorizontais(): { x: number; y: number }[] {
    const v = this.ultimaVarredura;
    if (!v) return [];
    const saida: { x: number; y: number }[] = [];
    for (let f = 0; f < v.direcoes_W.length; f++) {
      if (v.tipos[f] !== 'parede' || Math.abs(v.direcoes_W[f]!.z) > Z_HORIZONTAL) continue;
      const p = pontoDoFeixe(v, f);
      saida.push({ x: p.x, y: p.y });
    }
    return saida;
  }

  passo(): void {
    if (this.terminou) return;
    const sim = this.sim;
    if (sim.passos % this.passosLidar === 0) this.varrer();
    if (this.navegador) this.passoMapa();
    else this.passoBug();
    if (this.terminou) return;
    sim.passo();
    const p = sim.estado.pos_W;
    this.distanciaVoada += distancia(p, this.ultimaPos);
    this.ultimaPos = p;
    if (sim.passos % 50 === 0) this.rastro.push(p);

    if (sim.colisao) this.resultado = 'bateu-parede';
    else if (this.fase === 'final' && this.chegouNoDestino()) this.resultado = 'chegou';
    else if (this.fase === 'final' && this.navegador?.estado === 'sem-caminho')
      this.resultado = 'sem-caminho';
    else if (sim.tempo >= this.config.tempoMax) this.resultado = 'tempo-esgotado';
  }

  private chegouNoDestino(): boolean {
    if (this.navegador) return this.navegador.estado === 'chegou';
    const s = this.sim.estado;
    return distancia(s.pos_W, this.destino_W) < 0.15 && norma(s.vel_W) < 0.3;
  }

  avancar(n: number): void {
    for (let i = 0; i < n && !this.terminou; i++) this.passo();
  }

  rodar(): ResultadoDirecao {
    while (!this.terminou) this.passo();
    return this.resultado;
  }

  qualidade(): QualidadeMapa {
    return qualidadeMapa(this.mapa, this.cenario.mundo);
  }
}

function vizinhaLivre(cspace: ReturnType<typeof inflar>, c: Indice3): Indice3 | null {
  for (let dk = -1; dk <= 1; dk++)
    for (let dj = -1; dj <= 1; dj++)
      for (let di = -1; di <= 1; di++) {
        const v = { i: c.i + di, j: c.j + dj, k: c.k + dk };
        if (cspace.dentro(v.i, v.j, v.k) && !cspace.ocupado(v.i, v.j, v.k)) return v;
      }
  return null;
}
