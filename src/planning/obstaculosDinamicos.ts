import {
  cross,
  dot,
  EZ,
  EX,
  escala,
  limitarNorma,
  norma,
  normalizar,
  soma,
  somaEscalada,
  sub,
  ZERO,
  type Vec3,
} from '../core/vec3';
import { preverPosicao, type ObstaculoRastreado } from '../perception/rastreador';
import { capsulaDe } from '../world/agentes';
import {
  distanciaCaixaCapsula,
  distanciaPontoCapsula,
  distanciaPontoCaixa,
  pontoNoEixo,
  type CapsulaVertical,
} from '../world/geometria';
import type { GradeVoxels } from '../world/gradeVoxels';

/**
 * Obstáculos dinâmicos do lado do PLANEJADOR (Fase 5). Tudo aqui lê só o
 * que o rastreador estimou (posição + velocidade), nunca o mundo verdadeiro.
 *
 * Três ferramentas:
 *
 * 1. marcarObstaculos: escreve no mapa de crença os voxels que um obstáculo
 *    vai VARRER no próximo `horizonte` (previsão por velocidade constante).
 *    O A* da Fase 3 então desvia sozinho, sem saber que aquilo se move. É
 *    conservador: bloqueia o "rastro futuro" inteiro, não só onde o
 *    obstáculo vai estar quando o drone passar.
 *
 * 2. primeiroConflito: confere, NO TEMPO, se a trajetória atual passa perto
 *    de onde cada obstáculo vai estar no mesmo instante. É o gatilho do
 *    replanejamento: só replaneja quando há perigo.
 *
 * 3. desvioReativo: camada reativa local, para o que o replanejamento não
 *    pega a tempo (obstáculo que surge de repente ou muda de direção). Usa o
 *    ponto de maior aproximação (CPA) do movimento relativo.
 */

/** Cápsula prevista do obstáculo no instante t. */
export function capsulaPrevista(o: ObstaculoRastreado, t: number): CapsulaVertical {
  return capsulaDe(o.tipo, preverPosicao(o, t));
}

// ------------------------------------------------------------- 1. marcação

export interface OpcoesMarcacao {
  /** até quanto tempo à frente marcar, s */
  horizonte: number;
  /** passo da amostragem no tempo, s */
  dt: number;
  /**
   * folga além da superfície do obstáculo, m. O planejador ainda soma a
   * margem da inflação (0,15 m) por cima.
   */
  folga: number;
}

export const MARCACAO_PADRAO: OpcoesMarcacao = { horizonte: 1, dt: 0.1, folga: 0.1 };

export interface ResultadoMarcacao {
  /** mapa de crença = estático + obstáculos dinâmicos */
  crenca: GradeVoxels;
  /** índices lineares das células marcadas por obstáculos dinâmicos */
  marcadas: number[];
}

/**
 * Copia o mapa estático e marca como ocupada toda célula que chega a menos de
 * `folga` de algum obstáculo em algum instante de [t, t + horizonte].
 *
 * `livre` (opcional) é uma bolha em volta do drone onde o rastro FUTURO não
 * é marcado: se um obstáculo está vindo na direção do drone, o rastro dele
 * cobre o próprio drone e o A* diria "largada bloqueada". Liberando a bolha,
 * o A* acha a saída, e a camada reativa cuida do resto. Onde o obstáculo
 * está AGORA (s = 0) é sempre marcado, mesmo dentro da bolha: senão o
 * caminho poderia atravessar um obstáculo parado bem ao lado do drone.
 */
export function marcarObstaculos(
  estatico: GradeVoxels,
  obstaculos: readonly ObstaculoRastreado[],
  t: number,
  opcoes: Partial<OpcoesMarcacao> = {},
  livre?: { centro_W: Vec3; raio: number },
): ResultadoMarcacao {
  const o = { ...MARCACAO_PADRAO, ...opcoes };
  const crenca = estatico.clonar();
  const marcadas: number[] = [];
  const passos = Math.max(1, Math.ceil(o.horizonte / o.dt));
  for (const ob of obstaculos) {
    for (let s = 0; s <= passos; s++) {
      const cap = capsulaPrevista(ob, t + (o.horizonte * s) / passos);
      const alcance = cap.raio + o.folga;
      const lo = crenca.celulaDe(sub(cap.base_W, { x: alcance, y: alcance, z: alcance }));
      const hi = crenca.celulaDe(
        soma(cap.base_W, { x: alcance, y: alcance, z: cap.altura + alcance }),
      );
      for (let k = lo.k; k <= hi.k; k++) {
        for (let j = lo.j; j <= hi.j; j++) {
          for (let i = lo.i; i <= hi.i; i++) {
            if (!crenca.dentro(i, j, k) || crenca.ocupado(i, j, k)) continue;
            const caixa = crenca.caixa({ i, j, k });
            if (distanciaCaixaCapsula(caixa, cap) >= o.folga) continue;
            if (s > 0 && livre && distanciaPontoCaixa(livre.centro_W, caixa) < livre.raio) continue;
            crenca.definir(i, j, k, true);
            marcadas.push(crenca.indice(i, j, k));
          }
        }
      }
    }
  }
  return { crenca, marcadas };
}

// ------------------------------------------------------- 2. conflito no tempo

export interface Conflito {
  /** instante do conflito, s */
  tempo: number;
  /** obstáculo envolvido */
  id: number;
  /** distância prevista entre o centro do drone e a superfície do obstáculo, m */
  distancia: number;
}

/**
 * Amostra a posição planejada do drone `posicaoEm(t)` de `tAgora` até
 * `tAgora + horizonte` (passo `dt`) e devolve o primeiro instante em que ela
 * fica a menos de `folga` da cápsula prevista de algum obstáculo. null = sem
 * conflito.
 */
export function primeiroConflito(
  posicaoEm: (t: number) => Vec3,
  obstaculos: readonly ObstaculoRastreado[],
  tAgora: number,
  horizonte: number,
  folga: number,
  dt = 0.05,
): Conflito | null {
  if (obstaculos.length === 0) return null;
  const n = Math.max(1, Math.ceil(horizonte / dt));
  for (let s = 0; s <= n; s++) {
    const t = tAgora + (horizonte * s) / n;
    const p = posicaoEm(t);
    for (const ob of obstaculos) {
      const d = distanciaPontoCapsula(p, capsulaPrevista(ob, t));
      if (d < folga) return { tempo: t, id: ob.id, distancia: d };
    }
  }
  return null;
}

// --------------------------------------------------------- 3. camada reativa

export interface OpcoesReativo {
  /** distância (centro do drone → superfície) abaixo da qual reage, m */
  distanciaSegura: number;
  /** até quanto tempo à frente olhar a aproximação, s */
  horizonte: number;
  /** desvio pedido por metro de "invasão" da distância segura */
  ganho: number;
  /** maior desvio pedido, m */
  desvioMax: number;
}

export const REATIVO_PADRAO: OpcoesReativo = {
  distanciaSegura: 0.35,
  horizonte: 1.5,
  ganho: 1.5,
  desvioMax: 0.8,
};

export interface Ameaca {
  id: number;
  /** quando será a maior aproximação, a partir de agora, s */
  tMin: number;
  /** distância prevista na maior aproximação, m */
  dMin: number;
}

export interface ResultadoReativo {
  /** desvio de posição pedido (soma das contribuições), m */
  desvio_W: Vec3;
  ameacas: Ameaca[];
}

/**
 * Ponto de maior aproximação (CPA), supondo os dois em velocidade constante.
 *
 *   r(t) = r₀ + w·t       r₀ = drone − eixo do obstáculo,  w = v_drone − v_obst
 *   d²(t) = |r₀|² + 2(r₀·w)t + |w|²t²   →  mínimo em  t* = −(r₀·w)/|w|²
 *
 * t* é limitado a [0, horizonte]: se já estão se afastando, t* = 0 (agora é o
 * mais perto); se o mínimo é longe no futuro, olhamos só até o horizonte.
 * A separação no CPA, r(t*), dá a direção de fuga: afastar-se ao longo dela
 * é o jeito mais barato de aumentar a distância mínima.
 */
export function pontoDeMaiorAproximacao(
  r0: Vec3,
  w: Vec3,
  horizonte: number,
): { t: number; separacao: Vec3 } {
  const w2 = dot(w, w);
  const t = w2 < 1e-9 ? 0 : Math.min(horizonte, Math.max(0, -dot(r0, w) / w2));
  return { t, separacao: somaEscalada(r0, w, t) };
}

/**
 * Desvio reativo: para cada obstáculo cuja maior aproximação prevista fica
 * abaixo de `distanciaSegura`, empurra a referência para longe, ao longo da
 * separação no CPA, proporcional ao quanto invadiu. Se a colisão prevista é
 * de frente (separação ~0), foge para o lado (horizontal, perpendicular ao
 * movimento relativo), que é o que um piloto faria.
 *
 * A soma é limitada a `desvioMax`. Quem chama confere se o desvio não joga o
 * drone numa parede.
 */
export function desvioReativo(
  pos_W: Vec3,
  vel_W: Vec3,
  obstaculos: readonly ObstaculoRastreado[],
  tAgora: number,
  opcoes: Partial<OpcoesReativo> = {},
): ResultadoReativo {
  const o = { ...REATIVO_PADRAO, ...opcoes };
  let desvio = ZERO;
  const ameacas: Ameaca[] = [];
  for (const ob of obstaculos) {
    const cap = capsulaPrevista(ob, tAgora);
    // Para a pessoa, o "centro" é o ponto do eixo vertical mais perto do drone.
    const r0 = sub(pos_W, pontoNoEixo(pos_W, cap));
    const w = sub(vel_W, ob.vel_W);
    const cpa = pontoDeMaiorAproximacao(r0, w, o.horizonte);
    const dMin = norma(cpa.separacao) - cap.raio;
    if (dMin >= o.distanciaSegura) continue;
    ameacas.push({ id: ob.id, tMin: cpa.t, dMin });
    let dir = normalizar(cpa.separacao, ZERO);
    if (norma(dir) === 0) {
      // De frente: lado perpendicular ao movimento relativo (ou leste, se parados).
      dir = normalizar(cross(w, EZ), EX);
    }
    desvio = somaEscalada(desvio, dir, o.ganho * (o.distanciaSegura - dMin));
  }
  return { desvio_W: limitarNorma(desvio, o.desvioMax), ameacas };
}

/**
 * Desvio para um conflito já achado na trajetória: no instante do conflito,
 * o drone estaria em `pPlanejada_W`; empurra para longe do eixo do obstáculo
 * (de lado, se estiver exatamente em cima do eixo), proporcional ao quanto
 * invade `distanciaSegura`.
 */
export function desvioDeConflito(
  pPlanejada_W: Vec3,
  ob: ObstaculoRastreado,
  t: number,
  opcoes: Partial<OpcoesReativo> = {},
): Vec3 {
  const o = { ...REATIVO_PADRAO, ...opcoes };
  const cap = capsulaPrevista(ob, t);
  const r = sub(pPlanejada_W, pontoNoEixo(pPlanejada_W, cap));
  const d = norma(r) - cap.raio;
  if (d >= o.distanciaSegura) return ZERO;
  const dir = norma(r) > 1e-6 ? normalizar(r) : normalizar(cross(ob.vel_W, EZ), EX);
  return limitarNorma(escala(dir, o.ganho * (o.distanciaSegura - d)), o.desvioMax);
}

/**
 * Escolhe um desvio que não jogue o drone numa parede. Tenta, nesta ordem:
 *   1. o desvio pedido;
 *   2. o mesmo tamanho, girado ±45° e ±90° no plano horizontal (encostado
 *      numa parede, fugir "de lado" ainda afasta do obstáculo);
 *   3. o mesmo tamanho, para CIMA (passar por cima de uma pessoa ou de um
 *      pássaro baixo, quando não há espaço dos lados);
 * cada um reduzido pela metade até 2 vezes. Vale o primeiro com
 * `livre(origem, origem + desvio)`. Nenhum? Zero.
 */
export function desvioSeguro(
  origem_W: Vec3,
  desvio_W: Vec3,
  livre: (a: Vec3, b: Vec3) => boolean,
): Vec3 {
  const n = norma(desvio_W);
  if (n < 0.02) return ZERO;
  const girar = (ang: number): Vec3 => {
    const c = Math.cos(ang);
    const s = Math.sin(ang);
    return {
      x: c * desvio_W.x - s * desvio_W.y,
      y: s * desvio_W.x + c * desvio_W.y,
      z: desvio_W.z,
    };
  };
  const candidatos = [
    desvio_W,
    girar(Math.PI / 4),
    girar(-Math.PI / 4),
    girar(Math.PI / 2),
    girar(-Math.PI / 2),
    escala(EZ, n),
  ];
  for (let k = 0; k < 3; k++) {
    const f = Math.pow(0.5, k);
    for (const c of candidatos) {
      const d = escala(c, f);
      if (norma(d) < 0.02) continue;
      if (livre(origem_W, soma(origem_W, d))) return d;
    }
  }
  return ZERO;
}
