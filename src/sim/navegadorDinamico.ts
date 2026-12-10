import {
  distancia,
  escala,
  limitarNorma,
  norma,
  normalizar,
  soma,
  somaEscalada,
  sub,
  vec3,
  ZERO,
  type Vec3,
} from '../core/vec3';
import { guinada } from '../core/quat';
import type { ObstaculoRastreado } from '../perception/rastreador';
import { LIMITES_TRAJETORIA_PADRAO, type LimitesTrajetoria } from '../planning/limitesTrajetoria';
import { segmentoLivre } from '../planning/linhaDeVisada';
import {
  desvioDeConflito,
  desvioReativo,
  desvioSeguro,
  marcarObstaculos,
  MARCACAO_PADRAO,
  primeiroConflito,
  REATIVO_PADRAO,
  type Ameaca,
  type Conflito,
  type OpcoesMarcacao,
  type OpcoesReativo,
} from '../planning/obstaculosDinamicos';
import { inflar } from '../planning/inflacao';
import { planejar, type Plano } from '../planning/planejador';
import type {
  EstadoInicialTrajetoria,
  OrdemTrajetoria,
  TrajetoriaPolinomial,
} from '../planning/trajetoria';
import {
  OPCOES_TRAJETORIA_PADRAO,
  trajetoriaSegura,
  type ResultadoTrajetoria,
} from '../planning/trajetoriaSegura';
import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { limitesControleParaTrajetoria } from './navegacao';
import { SeguidorTrajetoria } from './seguidorTrajetoria';
import type { Simulador3D } from './simulador3d';

/**
 * Navegador da Fase 5: replanejamento rápido + camada reativa local (D8).
 *
 * Roda no ritmo do sensor (20 Hz). A cada chamada recebe as trilhas do
 * rastreador (o que o drone acha que sabe dos obstáculos que se movem) e
 * decide o que fazer. Máquina de estados:
 *
 *            conflito previsto            replanejou
 *   seguindo ─────────────────► replaneja ──────────► seguindo (trajetória nova)
 *      ▲                            │ falhou
 *      │ replanejou                 ▼
 *   esperando ◄──── parou ───── freando
 *      │  (tenta de novo a cada 0,5 s)
 *      └─► sem-caminho (nem o mapa estático tem caminho)
 *
 *   seguindo ──(trajetória acabou perto da chegada)──► chegou
 *
 * Replanejamento: marca o "rastro futuro" dos obstáculos no mapa de crença
 * (obstaculosDinamicos.ts), roda o A* + minimum snap da Fase 4 a partir do
 * estado ATUAL da referência (posição, velocidade, aceleração, jerk), para a
 * trajetória nova emendar suave na antiga.
 *
 * Camada reativa: em todo ciclo, mesmo sem replanejar, calcula um desvio de
 * fuga (CPA) e soma na referência. É a rede de segurança para o que muda
 * mais rápido do que o replanejamento consegue acompanhar.
 *
 * Tudo aqui lê só o mapa de crença estático e as trilhas; nunca o mundo.
 */

/** até esta distância do ponto de partida, a trajetória pode usar meia margem, m */
const RAIO_TOLERANCIA = 0.6;

export type EstadoNavegador = 'seguindo' | 'freando' | 'esperando' | 'chegou' | 'sem-caminho';

export interface ConfigNavegador {
  /** margem da inflação estática (ADR-016), m */
  margem: number;
  limites: LimitesTrajetoria;
  ordem: OrdemTrajetoria;
  marcacao: OpcoesMarcacao;
  /** quanto tempo da trajetória conferir contra as previsões, s */
  horizonteConflito: number;
  /** distância (centro do drone → superfície do obstáculo) que conta como conflito, m */
  folgaConflito: number;
  /** bolha em volta do drone que a marcação não bloqueia, m */
  raioLivre: number;
  /** intervalo mínimo entre replanejamentos, s */
  intervaloMinimo: number;
  /** com obstáculos à vista, replaneja também a cada tanto (para achar atalhos), s; 0 = nunca */
  intervaloPeriodico: number;
  reativo: boolean;
  opcoesReativo: OpcoesReativo;
  /** distância para considerar que chegou, m */
  raioChegada: number;
  /**
   * Fase 6 (ADR-025): "o ponto já foi visto livre?". Se definido, o trecho
   * da trajetória dentro da distância de frenagem (+ `folgaVista`) precisa
   * cair em células que o sensor já viu livres; senão o drone freia. null =
   * não confere (o mapa é conhecido, como nas Fases 3 a 5).
   */
  conhecidoLivre: ((p_W: Vec3) => boolean) | null;
  /** distância a mais além da frenagem que precisa estar vista, m */
  folgaVista: number;
}

export const NAVEGADOR_PADRAO: ConfigNavegador = {
  margem: 0.15,
  limites: LIMITES_TRAJETORIA_PADRAO,
  ordem: 4,
  marcacao: MARCACAO_PADRAO,
  horizonteConflito: 1.5,
  folgaConflito: 0.2,
  raioLivre: 0.4,
  intervaloMinimo: 0.25,
  intervaloPeriodico: 1.5,
  reativo: true,
  opcoesReativo: REATIVO_PADRAO,
  raioChegada: 0.15,
  conhecidoLivre: null,
  folgaVista: 0.3,
};

export type TipoEvento =
  'plano-inicial' | 'conflito' | 'replanejou' | 'freou' | 'retomou' | 'sem-caminho' | 'chegou';

export interface EventoNavegador {
  tempo: number;
  tipo: TipoEvento;
  texto: string;
}

/** Resultado de uma tentativa de planejamento. */
export interface TentativaPlano {
  ok: boolean;
  motivo: string;
  plano: Plano | null;
  trajetoria: ResultadoTrajetoria | null;
  /** mapa de crença usado (estático + obstáculos marcados) */
  crenca: GradeVoxels;
  marcadas: number[];
  /** tempo de CPU gasto, ms (preenchido por quem mede) */
  ms?: number;
}

/**
 * Estado inicial do replanejamento: velocidade e aceleração da referência
 * atual, limitadas para a alocação de tempo conseguir caber. O jerk começa
 * em zero de propósito: herdar o jerk de uma curva fechada (dezenas de m/s³)
 * faz o polinômio novo "embalar" no começo e torna o ajuste de tempo
 * instável. O salto de jerk só aparece como um degrau pequeno na taxa
 * angular pedida (feedforward), que o laço de taxa absorve.
 */
function estadoInicialNosLimites(
  ref: { vel_W?: Vec3 | undefined; acel_W?: Vec3 | undefined },
  l: LimitesTrajetoria,
): EstadoInicialTrajetoria {
  return {
    vel_W: limitarNorma(ref.vel_W ?? ZERO, 0.95 * l.vMax),
    acel_W: limitarNorma(ref.acel_W ?? ZERO, 0.9 * l.aMax),
    jerk_W: ZERO,
  };
}

export class NavegadorDinamico {
  estado: EstadoNavegador = 'seguindo';
  readonly config: ConfigNavegador;
  readonly eventos: EventoNavegador[] = [];
  replanejamentos = 0;
  /** quantos ciclos a camada reativa pediu desvio */
  ciclosReativos = 0;
  /** última tentativa de plano (para desenhar) */
  ultimaTentativa: TentativaPlano | null = null;
  /** última trajetória aceita */
  trajetoriaAtual: ResultadoTrajetoria | null = null;
  ultimoConflito: Conflito | null = null;
  ameacas: Ameaca[] = [];
  /** desvio reativo pedido no último ciclo, m */
  desvio_W: Vec3 = ZERO;
  private ultimoReplanejamento = -Infinity;
  private ultimaTentativaParado = -Infinity;
  /** ponto em que o drone segura posição quando freando/esperando */
  private pontoDeEspera: Vec3 = ZERO;
  /** Fase 6: quantas vezes freou por não ter visto o caminho à frente */
  vezesSemVisao = 0;
  /** Fase 6: replanejamentos causados por paredes descobertas */
  replanejamentosMapa = 0;
  /** Fase 6: o mapa de crença mudou e a trajetória ainda não foi conferida */
  private mapaPendente = false;
  /** Fase extra: a chegada mudou com o drone seguindo; replanejar no próximo ciclo */
  private replanejarJa = false;
  /** quantas vezes o planejador rodou (A* + trajetória), com sucesso ou não */
  planejamentos = 0;
  /** CPU gasta no planejador (A* + trajetória), ms (soma; Fase 7, benchmark) */
  msPlanejamento = 0;
  /** a chegada para a qual a trajetória atual foi planejada */
  private chegadaPlanejada: Indice3 | null = null;

  constructor(
    readonly sim: Simulador3D,
    /** mapa de crença ESTÁTICO (o que o drone sabe das paredes) */
    readonly crencaEstatica: GradeVoxels,
    public chegada: Indice3,
    config: Partial<ConfigNavegador> = {},
  ) {
    this.config = { ...NAVEGADOR_PADRAO, ...config };
  }

  get chegada_W(): Vec3 {
    return this.crencaEstatica.centro(this.chegada);
  }

  private evento(tipo: TipoEvento, texto: string): void {
    this.eventos.push({ tempo: this.sim.tempo, tipo, texto });
  }

  /**
   * Planeja de `pos_W` até a chegada, com os obstáculos marcados.
   * `inicio` = estado em movimento (replanejamento em voo); ausente = parado.
   */
  planejarDe(
    pos_W: Vec3,
    inicio: EstadoInicialTrajetoria | undefined,
    obstaculos: readonly ObstaculoRastreado[],
    tempo: number,
  ): TentativaPlano {
    const t0 = performance.now();
    try {
      return this.planejarDeSemMedir(pos_W, inicio, obstaculos, tempo);
    } finally {
      this.planejamentos++;
      this.msPlanejamento += performance.now() - t0;
    }
  }

  private planejarDeSemMedir(
    pos_W: Vec3,
    inicio: EstadoInicialTrajetoria | undefined,
    obstaculos: readonly ObstaculoRastreado[],
    tempo: number,
  ): TentativaPlano {
    const c = this.config;
    const { crenca, marcadas } = marcarObstaculos(
      this.crencaEstatica,
      obstaculos,
      tempo,
      c.marcacao,
      { centro_W: pos_W, raio: c.raioLivre },
    );
    const falha = (motivo: string, plano: Plano | null = null): TentativaPlano => ({
      ok: false,
      motivo,
      plano,
      trajetoria: null,
      crenca,
      marcadas,
    });

    const largada = this.celulaDeLargada(crenca, pos_W);
    if (!largada) return falha('largada-bloqueada');
    const plano = planejar(crenca, largada, this.chegada, { margem: c.margem });
    if (plano.motivo !== 'ok') return falha(plano.motivo, plano);

    // O A* parte do CENTRO da célula; o drone está em pos_W. Troca o primeiro
    // ponto por pos_W, se a linha de visada deixar; senão passa pelo centro.
    const livre = (a: Vec3, b: Vec3) => segmentoLivre(crenca, c.margem, a, b, true);
    const resto = plano.waypoints_W.slice(1);
    const centro = plano.waypoints_W[0]!;
    let pontos: Vec3[];
    if (resto.length === 0) pontos = [pos_W, centro];
    else if (livre(pos_W, resto[0]!)) pontos = [pos_W, ...resto];
    else pontos = [pos_W, centro, ...resto];
    // Se já está em cima do ponto final, um "trecho" de 1 mm resolve a geometria.
    if (distancia(pontos[0]!, pontos[1]!) < 1e-3 && pontos.length === 2)
      pontos = [pos_W, vec3(pos_W.x, pos_W.y, pos_W.z + 1e-3)];

    // Perto de uma parede (depois de um desvio, por exemplo), o começo da
    // trajetória pode não passar no teste com a margem inteira. Até
    // `RAIO_TOLERANCIA` do ponto de partida aceitamos metade da margem
    // (0,075 m, ainda maior que o raio do drone): o drone já está ali.
    const livreComTolerancia = (a: Vec3, b: Vec3) =>
      livre(a, b) ||
      (Math.min(distancia(a, pos_W), distancia(b, pos_W)) < RAIO_TOLERANCIA &&
        segmentoLivre(crenca, c.margem / 2, a, b, true));
    // Pontos repetidos (a menos de 1 cm) viram trechos de comprimento zero:
    // atrapalham a alocação de tempo e podem deixar o sistema linear singular.
    pontos = pontos.filter((p, i) => i === 0 || distancia(p, pontos[i - 1]!) > 0.01);
    if (pontos.length < 2) pontos = [pos_W, vec3(pos_W.x, pos_W.y, pos_W.z + 1e-3)];
    let r: ResultadoTrajetoria;
    try {
      r = this.gerarTrajetoria(pontos, livreComTolerancia, inicio);
    } catch (e) {
      return falha(`erro numérico na trajetória (${(e as Error).message})`, plano);
    }
    if (r.colide) return { ...falha('a trajetória suave não coube no espaço livre', plano) };
    return { ok: true, motivo: 'ok', plano, trajetoria: r, crenca, marcadas };
  }

  private gerarTrajetoria(
    pontos: Vec3[],
    livre: (a: Vec3, b: Vec3) => boolean,
    inicio: EstadoInicialTrajetoria | undefined,
  ): ResultadoTrajetoria {
    const c = this.config;
    return trajetoriaSegura(pontos, livre, {
      ...OPCOES_TRAJETORIA_PADRAO,
      ordem: c.ordem,
      limites: c.limites,
      inicio,
      // Em voo, se 4 rodadas de correção não bastam, é a velocidade atual
      // que joga a curva na parede: melhor frear do que insistir (e gastar CPU).
      maxIteracoes: inicio ? 4 : OPCOES_TRAJETORIA_PADRAO.maxIteracoes,
    });
  }

  /**
   * Célula de partida do A*: a do drone, se estiver livre no C-space. Se não
   * (o drone está dentro da margem de uma parede ou de um obstáculo
   * marcado), a vizinha livre mais perto que ele alcança em linha reta com
   * meia margem. null = encurralado.
   */
  private celulaDeLargada(crenca: GradeVoxels, pos_W: Vec3): Indice3 | null {
    const c = crenca.celulaDe(pos_W);
    if (!crenca.dentro(c.i, c.j, c.k)) return null;
    const cspace = inflar(crenca, this.config.margem, true);
    if (!cspace.ocupado(c.i, c.j, c.k)) return c;
    let melhor: Indice3 | null = null;
    let dMelhor = Infinity;
    for (let dk = -1; dk <= 1; dk++)
      for (let dj = -1; dj <= 1; dj++)
        for (let di = -1; di <= 1; di++) {
          const v = { i: c.i + di, j: c.j + dj, k: c.k + dk };
          if (!cspace.dentro(v.i, v.j, v.k) || cspace.ocupado(v.i, v.j, v.k)) continue;
          const centro = crenca.centro(v);
          const d = distancia(centro, pos_W);
          if (d >= dMelhor) continue;
          if (!segmentoLivre(crenca, this.config.margem / 2, pos_W, centro, true)) continue;
          melhor = v;
          dMelhor = d;
        }
    return melhor;
  }

  /**
   * Fase extra (exploração por direção): troca o destino em voo. A meta
   * virtual muda conforme o drone descobre o mapa. Seguindo: força um
   * replanejamento no próximo ciclo (do estado atual, emendando suave).
   * Parado (esperando, freando ou chegou na meta antiga): volta a
   * "esperando" e tenta um plano novo já no próximo ciclo.
   */
  trocarChegada(c: Indice3): void {
    this.chegada = c;
    if (this.estado === 'seguindo' && this.sim.trajetoria) {
      this.replanejarJa = true;
      return;
    }
    if (this.estado === 'chegou' || this.estado === 'sem-caminho') this.trocarChegadaParado();
    this.ultimaTentativaParado = -Infinity;
  }

  /** Segura posição onde está e passa a "esperando" (tenta um plano já). */
  private trocarChegadaParado(): void {
    this.pontoDeEspera = this.sim.estado.pos_W;
    const psi = this.sim.trajetoria?.rumo ?? guinada(this.sim.estado.q_WB);
    this.sim.definirTrajetoria(null);
    this.sim.alvo = { pos_W: this.pontoDeEspera, psi };
    this.sim.mudarModo('posicao');
    this.estado = 'esperando';
    this.ultimaTentativaParado = -Infinity;
  }

  /**
   * Fase 6: avisa que o mapa de crença (`crencaEstatica`, que o LIDAR
   * atualiza no lugar) ganhou paredes novas. No próximo ciclo o navegador
   * confere se o resto da trajetória ainda passa com a margem; se não,
   * replaneja do estado atual (ou freia, se não achar caminho).
   */
  mapaMudou(): void {
    this.mapaPendente = true;
  }

  /**
   * O que falta da trajetória atual está livre no mapa de crença? Confere
   * trechos retos de 0,1 s da trajetória, com a margem inteira (meia margem
   * até `RAIO_TOLERANCIA` do drone, como no planejamento).
   */
  trajetoriaLivre(): boolean {
    const seg = this.sim.trajetoria;
    if (!seg || seg.etapa !== 'seguindo') return true;
    const traj = seg.trajetoria;
    const margem = this.config.margem;
    const inicio = Math.min(Math.max(this.sim.tempo - seg.t0, 0), traj.duracao);
    const p0 = traj.derivada(inicio, 0);
    let anterior = p0;
    for (let t = inicio + 0.1; ; t += 0.1) {
      const p = traj.derivada(Math.min(t, traj.duracao), 0);
      const m = distancia(anterior, p0) < RAIO_TOLERANCIA ? margem / 2 : margem;
      if (!segmentoLivre(this.crencaEstatica, m, anterior, p, true)) return false;
      if (t >= traj.duracao) return true;
      anterior = p;
    }
  }

  /**
   * O trecho da trajetória a partir de `tInicio` até a distância de
   * frenagem (v²/2a) + `folgaVista` passa só por células já vistas livres?
   * Sempre true se `conhecidoLivre` não foi definido.
   */
  frenteVista(traj: TrajetoriaPolinomial, tInicio: number, v: number): boolean {
    const livre = this.config.conhecidoLivre;
    if (!livre) return true;
    const alcance = (v * v) / (2 * this.config.limites.aMax) + this.config.folgaVista;
    let anterior = traj.derivada(Math.min(Math.max(tInicio, 0), traj.duracao), 0);
    let s = 0;
    for (let t = Math.max(tInicio, 0); s <= alcance; t += 0.02) {
      const p = traj.derivada(Math.min(t, traj.duracao), 0);
      s += distancia(p, anterior);
      anterior = p;
      if (!livre(p)) return false;
      if (t >= traj.duracao) break;
    }
    return true;
  }

  /** Entrega a trajetória ao simulador. `jaVoando` = começa já (sem decolar). */
  private aplicar(t: TentativaPlano, tempo: number, jaVoando: boolean): void {
    const r = t.trajetoria!;
    // Rumo inicial = o atual (da trajetória anterior ou do próprio drone):
    // um salto de guinada atrapalha a inclinação (ver seguidorTrajetoria.ts).
    const psi = this.sim.trajetoria?.rumo ?? (jaVoando ? guinada(this.sim.estado.q_WB) : undefined);
    const seg = new SeguidorTrajetoria(r.trajetoria, true, 0.3, psi);
    if (jaVoando) seg.comecarAgora(tempo);
    this.sim.controle.limites = limitesControleParaTrajetoria(this.config.limites);
    this.sim.definirTrajetoria(seg);
    this.sim.mudarModo('posicao');
    this.trajetoriaAtual = r;
    this.chegadaPlanejada = this.chegada;
    this.estado = 'seguindo';
    this.ultimoReplanejamento = tempo;
  }

  /** Primeiro plano, com o drone parado na largada (ou no chão embaixo dela). */
  iniciar(largada_W: Vec3, obstaculos: readonly ObstaculoRastreado[] = []): TentativaPlano {
    const tempo = this.sim.tempo;
    const t = this.planejarDe(largada_W, undefined, obstaculos, tempo);
    this.ultimaTentativa = t;
    if (!t.ok) {
      // Se o problema são só os obstáculos móveis, espera na largada.
      if (this.planejarDe(largada_W, undefined, [], tempo).ok) {
        this.pontoDeEspera = largada_W;
        this.sim.definirTrajetoria(null);
        this.sim.alvo = { pos_W: largada_W, psi: 0 };
        this.sim.mudarModo('posicao');
        this.estado = 'esperando';
        this.ultimaTentativaParado = tempo;
        this.evento('freou', `Obstáculos no caminho logo na largada (${t.motivo}): esperando.`);
        return t;
      }
      this.estado = 'sem-caminho';
      this.evento('sem-caminho', `Sem plano inicial: ${t.motivo}.`);
      return t;
    }
    this.aplicar(t, tempo, false);
    this.evento('plano-inicial', 'Plano inicial pronto.');
    return t;
  }

  /**
   * Zera os integradores de velocidade em x e y (achado da Fase 6). Numa
   * freada o erro de velocidade é enorme por meio segundo e o integrador
   * (ki = 1, ADR-013) acumula ~1 m/s². Ao retomar, esse resto empurrava o
   * drone para o lado por segundos: 15–25 cm de erro de seguimento, o
   * bastante para raspar numa coluna. O de z fica: ele guarda o ajuste do
   * empuxo para pairar.
   */
  private zerarIntegradoresHorizontais(): void {
    const [px, py] = this.sim.controle.pidVel;
    px.reiniciar();
    py.reiniciar();
  }

  /** Segura posição no ponto de parada mais próximo (freando). */
  private frear(motivo: string): void {
    const s = this.sim.estado;
    const v = norma(s.vel_W);
    // Ponto de parada com a aceleração máxima: d = v²/(2a), na direção do movimento.
    const dParada = (v * v) / (2 * this.config.limites.aMax);
    // Com trajetória em andamento, o ponto de parada fica SOBRE ela (que já
    // foi conferida contra o mapa), na distância de frenagem; em linha reta
    // pela velocidade, numa curva, ele poderia cair perto de uma parede.
    const seg = this.sim.trajetoria;
    let parada = v > 0.05 ? somaEscalada(s.pos_W, s.vel_W, dParada / v) : s.pos_W;
    if (seg && seg.etapa === 'seguindo' && v > 0.05) {
      const traj = seg.trajetoria;
      let t = Math.min(Math.max(this.sim.tempo - seg.t0, 0), traj.duracao);
      let p = traj.derivada(t, 0);
      for (let andado = 0; andado < dParada && t < traj.duracao;) {
        t = Math.min(t + 0.02, traj.duracao);
        const q = traj.derivada(t, 0);
        andado += distancia(p, q);
        p = q;
      }
      parada = p;
    }
    const ok = segmentoLivre(this.crencaEstatica, this.config.margem, s.pos_W, parada, true);
    this.pontoDeEspera = ok ? parada : s.pos_W;
    const psi = this.sim.trajetoria?.rumo ?? guinada(s.q_WB);
    this.sim.definirTrajetoria(null);
    this.sim.alvo = { pos_W: this.pontoDeEspera, psi };
    this.estado = 'freando';
    this.zerarIntegradoresHorizontais();
    this.ultimaTentativaParado = this.sim.tempo;
    this.evento('freou', `Freando: ${motivo}.`);
  }

  /**
   * Camada reativa. Dois modos:
   *
   *   em trajetória: reage só a um conflito IMINENTE (menos de
   *     `opcoesReativo.horizonte` s) já achado na trajetória planejada,
   *     empurrando a referência para longe do obstáculo no instante do
   *     conflito. (Usar a velocidade atual em linha reta, como no modo
   *     parado, dá alarme falso em curvas: o drone não vai seguir reto.)
   *
   *   parado (decolando, freando, esperando): ponto de maior aproximação
   *     (CPA) com a velocidade atual. O desvio é medido a partir de onde o
   *     drone ESTÁ e vira o novo ponto de espera: o drone vai se afastando
   *     enquanto a ameaça continuar (senão ficaria preso a uma distância fixa
   *     do ponto antigo e o obstáculo o alcançaria). E pede sempre o desvio
   *     máximo: com um erro pequeno o laço de posição responde devagar.
   *
   * Nos dois casos, `desvioSeguro` garante que o desvio não joga o drone
   * numa parede (mapa de crença estático).
   */
  private camadaReativa(
    obstaculos: readonly ObstaculoRastreado[],
    emTrajetoria: boolean,
    conflito: Conflito | null,
  ): void {
    const sim = this.sim;
    const c = this.config;
    const o = c.opcoesReativo;
    const s = sim.estado;
    const seg = sim.trajetoria;
    const livre = (a: Vec3, b: Vec3) => segmentoLivre(this.crencaEstatica, c.margem, a, b, true);
    this.ameacas = [];
    let desvio = ZERO;
    if (c.reativo && obstaculos.length > 0) {
      if (emTrajetoria && seg) {
        const base = sub(seg.referencia.pos_W, seg.desvio_W);
        const ob = conflito && obstaculos.find((x) => x.id === conflito.id);
        if (conflito && ob && conflito.tempo - sim.tempo <= o.horizonte) {
          const traj = seg.trajetoria;
          const p = traj.derivada(Math.min(conflito.tempo - seg.t0, traj.duracao), 0);
          const d = desvioDeConflito(p, ob, conflito.tempo, o);
          this.ameacas = [
            { id: ob.id, tMin: conflito.tempo - sim.tempo, dMin: conflito.distancia },
          ];
          desvio = desvioSeguro(base, d, livre);
        }
        // O desvio aplicado é filtrado: se a trajetória fez uma curva perto
        // de uma parede, o que sobrou do desvio antigo pode apontar para
        // ela. Nesse caso, corta direto para o desvio novo (seguro).
        if (!livre(base, soma(base, seg.desvio_W))) seg.desvio_W = desvio;
      } else {
        const r = desvioReativo(s.pos_W, s.vel_W, obstaculos, sim.tempo, o);
        this.ameacas = r.ameacas;
        const pedido =
          norma(r.desvio_W) === 0 || seg ? r.desvio_W : escala(normalizar(r.desvio_W), o.desvioMax);
        desvio = desvioSeguro(seg ? seg.referencia.pos_W : s.pos_W, pedido, livre);
      }
      if (norma(desvio) > 0) this.ciclosReativos++;
    }
    this.desvio_W = desvio;
    if (seg) seg.desvioAlvo_W = desvio;
    else {
      if (norma(desvio) > 0) this.pontoDeEspera = soma(s.pos_W, desvio);
      sim.alvo = { ...sim.alvo, pos_W: this.pontoDeEspera };
    }
  }

  /** Um ciclo (20 Hz). `obstaculos` = trilhas do rastreador. */
  atualizar(obstaculos: readonly ObstaculoRastreado[]): void {
    const sim = this.sim;
    const c = this.config;
    const tempo = sim.tempo;
    const s = sim.estado;
    if (sim.colisao || this.estado === 'chegou' || this.estado === 'sem-caminho') return;

    // ---- conflito previsto (só quando há trajetória em andamento):
    //      a posição planejada × a previsão de cada obstáculo, no mesmo instante
    const seg = sim.trajetoria;
    const emTrajetoria = this.estado === 'seguindo' && seg !== null && seg.etapa === 'seguindo';
    let conflito: Conflito | null = null;
    if (emTrajetoria) {
      const traj = seg.trajetoria;
      conflito = primeiroConflito(
        (t) => traj.derivada(Math.min(t - seg.t0, traj.duracao), 0),
        obstaculos,
        tempo,
        c.horizonteConflito,
        c.folgaConflito,
      );
    }
    this.ultimoConflito = conflito;

    // ---- camada reativa (sempre)
    this.camadaReativa(obstaculos, emTrajetoria, conflito);

    // ---- estados
    if (this.estado === 'seguindo') {
      if (!seg) return;
      if (seg.terminou && distancia(s.pos_W, this.chegada_W) < c.raioChegada) {
        this.estado = 'chegou';
        this.evento('chegou', `Chegou em ${tempo.toFixed(1)} s.`);
        return;
      }
      // Fase extra: a chegada mudou e a trajetória antiga acabou longe dela
      // (o replanejamento em voo falhou). Para e planeja de novo, parado.
      if (seg.terminou && this.chegada !== this.chegadaPlanejada) {
        this.trocarChegadaParado();
        return;
      }
      if (!emTrajetoria) return;

      const desdeUltimo = tempo - this.ultimoReplanejamento;
      // Fase 6: o mapa de crença mudou (LIDAR). A trajetória ainda passa?
      let bloqueada = false;
      if (this.mapaPendente && desdeUltimo >= c.intervaloMinimo) {
        this.mapaPendente = false;
        bloqueada = !this.trajetoriaLivre();
      }
      const periodico =
        c.intervaloPeriodico > 0 && obstaculos.length > 0 && desdeUltimo >= c.intervaloPeriodico;
      const novaChegada = this.replanejarJa;
      this.replanejarJa = false;
      if (
        !(conflito && desdeUltimo >= c.intervaloMinimo) &&
        !periodico &&
        !bloqueada &&
        !novaChegada
      ) {
        // Fase 6: não entrar em espaço que o sensor ainda não viu.
        const v = norma(seg.referencia.vel_W ?? ZERO);
        if (!this.frenteVista(seg.trajetoria, tempo - seg.t0, v)) {
          this.vezesSemVisao++;
          this.frear('o caminho logo à frente ainda não foi visto');
        }
        return;
      }

      // Replaneja a partir da referência atual (sem o desvio reativo, que é
      // temporário), para a trajetória nova emendar sem solavanco.
      const ref = seg.referencia;
      const pos = sub(ref.pos_W, seg.desvio_W);
      const t = this.planejarDe(pos, estadoInicialNosLimites(ref, c.limites), obstaculos, tempo);
      this.ultimaTentativa = t;
      if (t.ok) {
        this.aplicar(t, tempo, true);
        this.replanejamentos++;
        if (bloqueada) this.replanejamentosMapa++;
        this.evento(
          'replanejou',
          conflito
            ? `Conflito previsto com o obstáculo ${conflito.id} em ${(conflito.tempo - tempo).toFixed(1)} s: replanejou.`
            : bloqueada
              ? 'O mapa mostrou uma parede no caminho: replanejou.'
              : novaChegada
                ? 'Meta nova: replanejou.'
                : 'Replanejamento periódico.',
        );
      } else if (conflito || bloqueada) {
        this.frear(`não achou desvio (${t.motivo})`);
      } else {
        this.ultimoReplanejamento = tempo; // periódico falhou: segue o plano atual
        // Meta nova que não deu para emendar em voo: tenta de novo depois
        // do intervalo mínimo (e, se a trajetória antiga acabar, parado).
        if (novaChegada) this.replanejarJa = true;
      }
      return;
    }

    // freando / esperando
    if (this.estado === 'freando' && norma(s.vel_W) < 0.3) this.estado = 'esperando';
    if (this.estado === 'esperando' && tempo - this.ultimaTentativaParado >= 0.5) {
      this.ultimaTentativaParado = tempo;
      // "Parado" não é zero: a camada reativa pode estar mexendo o drone.
      // Começa da velocidade real, para a trajetória não dar um tranco.
      const inicio = estadoInicialNosLimites({ vel_W: s.vel_W }, c.limites);
      const t = this.planejarDe(s.pos_W, inicio, obstaculos, tempo);
      this.ultimaTentativa = t;
      if (t.ok && !this.frenteVista(t.trajetoria!.trajetoria, 0, norma(s.vel_W))) {
        return; // Fase 6: o plano entra em espaço não visto; continua esperando
      }
      if (t.ok) {
        this.zerarIntegradoresHorizontais();
        this.aplicar(t, tempo, true);
        this.replanejamentos++;
        this.evento('retomou', 'Caminho livre de novo: retomou o voo.');
        return;
      }
      // Sem caminho nem no mapa estático (o A* falha sem obstáculos)?
      // Então não adianta esperar.
      const soEstatico = this.planejarDe(s.pos_W, undefined, [], tempo);
      // (Largada bloqueada não conta: o drone pode sair dali com a camada
      // reativa, ou o mapa do LIDAR pode mudar.)
      if (!soEstatico.ok && soEstatico.plano && soEstatico.plano.motivo !== 'ok') {
        this.estado = 'sem-caminho';
        this.evento('sem-caminho', `Sem caminho mesmo sem obstáculos: ${soEstatico.motivo}.`);
      }
    }
  }
}
