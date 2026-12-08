import { resolverLinear } from '../core/linalg';
import { distancia, escala, vec3, ZERO, type Vec3 } from '../core/vec3';

/**
 * Trajetória polinomial por trechos, de "derivada mínima" (Fase 4, ADR-017).
 *
 * Problema (Mellinger & Kumar 2011; Richter, Bry & Roy 2016): dados os
 * waypoints w₀…w_M e a duração T_i de cada trecho, achar p(t) que passa pelos
 * waypoints nos instantes certos e minimiza
 *
 *     J = ∫ ‖ dʳp/dtʳ ‖² dt          r = 4: snap (padrão, D7)   r = 3: jerk
 *
 * começando e terminando parado (derivadas 1…r−1 nulas nas pontas). Na Fase 5
 * a largada pode ser em movimento (velocidade, aceleração e jerk dados).
 *
 * Resultado clássico do cálculo variacional (equação de Euler–Lagrange:
 * d²ʳp/dt²ʳ = 0 em cada trecho): a solução ótima é um polinômio de grau
 * 2r − 1 em cada trecho (7 para snap) e, nos waypoints do meio, as derivadas
 * 1…2r − 2 são contínuas (até a 6ª, para snap). Então não precisamos de um
 * otimizador: basta montar e resolver um sistema LINEAR com exatamente uma
 * equação por coeficiente. Contagem para M trechos (2r coeficientes cada):
 *
 *     largada:           posição + derivadas 1…r−1 = 0        →  r
 *     chegada:           idem                                 →  r
 *     cada waypoint do meio: posição no fim do trecho anterior,
 *       posição no início do seguinte, continuidade 1…2r−2     →  2r
 *     total: 2r + 2r·(M − 1) = 2r·M  ✓
 *
 * Os três eixos são independentes e usam a mesma matriz (só muda o lado
 * direito), então resolvemos uma vez com três colunas.
 *
 * Tempo normalizado: em cada trecho, p(t) = Σ c_k τᵏ com τ = (t − t_i)/T_i ∈
 * [0, 1]. Assim os coeficientes ficam todos na escala dos metros (bom para o
 * condicionamento) e a d-ésima derivada em t é (1/T_i)ᵈ vezes a derivada em τ.
 */

/** 3 = minimum jerk (grau 5), 4 = minimum snap (grau 7). */
export type OrdemTrajetoria = 3 | 4;

/** Posição e derivadas num instante (o que o controlador precisa). */
export interface PontoTrajetoria {
  pos_W: Vec3;
  vel_W: Vec3;
  acel_W: Vec3;
  jerk_W: Vec3;
}

/**
 * Estado inicial em movimento (Fase 5, replanejamento em voo): velocidade,
 * aceleração e jerk no instante 0. Sem isso, a trajetória começa parada.
 * O minimum jerk (r = 3) só usa velocidade e aceleração.
 */
export interface EstadoInicialTrajetoria {
  vel_W: Vec3;
  acel_W: Vec3;
  jerk_W: Vec3;
}

/** k!/(k−d)!: coeficiente da d-ésima derivada de τᵏ. */
function fatorDerivada(k: number, d: number): number {
  let f = 1;
  for (let i = 0; i < d; i++) f *= k - i;
  return f;
}

/**
 * Linha com os coeficientes de dᵈp/dτᵈ em τ (0 ou 1) para um polinômio de
 * grau `n − 1`: entrada k vale k!/(k−d)!·τ^(k−d).
 */
function linhaDerivada(n: number, d: number, tau: 0 | 1): number[] {
  const l = new Array<number>(n).fill(0);
  for (let k = d; k < n; k++)
    l[k] = tau === 0 ? (k === d ? fatorDerivada(k, d) : 0) : fatorDerivada(k, d);
  return l;
}

export class TrajetoriaPolinomial {
  /** instante de início de cada trecho (t₀ = 0), s */
  readonly inicios: number[];
  readonly duracao: number;

  constructor(
    readonly ordem: OrdemTrajetoria,
    readonly waypoints_W: readonly Vec3[],
    readonly tempos: readonly number[],
    /** coef[i][k] = coeficiente de τᵏ do trecho i, por eixo */
    readonly coef: readonly (readonly Vec3[])[],
  ) {
    this.inicios = [];
    let t = 0;
    for (const T of tempos) {
      this.inicios.push(t);
      t += T;
    }
    this.duracao = t;
  }

  get trechos(): number {
    return this.tempos.length;
  }

  /** Trecho que contém t (satura nas pontas) e o τ local. */
  localizar(t: number): { i: number; tau: number } {
    const M = this.trechos;
    if (t <= 0) return { i: 0, tau: 0 };
    if (t >= this.duracao) return { i: M - 1, tau: 1 };
    // Poucos trechos (dezenas): busca linear é suficiente.
    let i = 0;
    while (i < M - 1 && t >= this.inicios[i + 1]!) i++;
    return { i, tau: (t - this.inicios[i]!) / this.tempos[i]! };
  }

  /** d-ésima derivada em relação ao tempo no instante t (d = 0: posição). */
  derivada(t: number, d: number): Vec3 {
    const { i, tau } = this.localizar(t);
    const c = this.coef[i]!;
    let x = 0;
    let y = 0;
    let z = 0;
    // Horner na derivada: Σ_{k≥d} k!/(k−d)!·c_k·τ^(k−d)
    for (let k = c.length - 1; k >= d; k--) {
      const f = fatorDerivada(k, d);
      x = x * tau + f * c[k]!.x;
      y = y * tau + f * c[k]!.y;
      z = z * tau + f * c[k]!.z;
    }
    const s = Math.pow(this.tempos[i]!, -d);
    return vec3(x * s, y * s, z * s);
  }

  amostrar(t: number): PontoTrajetoria {
    return {
      pos_W: this.derivada(t, 0),
      vel_W: this.derivada(t, 1),
      acel_W: this.derivada(t, 2),
      jerk_W: this.derivada(t, 3),
    };
  }

  /**
   * Custo J = ∫‖dʳp/dtʳ‖² dt, integrado exatamente (Gauss–Legendre com
   * pontos suficientes para o grau do integrando). Usado nos testes.
   */
  custo(): number {
    // Integrando de grau 2·(2r−1−r) = 2r − 2 ≤ 6 → 4 pontos de Gauss são exatos.
    const xs = [-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526];
    const ws = [0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538];
    let J = 0;
    for (let i = 0; i < this.trechos; i++) {
      const T = this.tempos[i]!;
      for (let g = 0; g < 4; g++) {
        const t = this.inicios[i]! + (T * (xs[g]! + 1)) / 2;
        const v = this.derivada(Math.min(t, this.duracao), this.ordem);
        J += ((ws[g]! * T) / 2) * (v.x * v.x + v.y * v.y + v.z * v.z);
      }
    }
    return J;
  }
}

/**
 * Monta e resolve o sistema linear descrito no topo do arquivo.
 * `waypoints` tem M + 1 pontos e `tempos` tem M durações positivas.
 */
export function gerarTrajetoria(
  waypoints_W: readonly Vec3[],
  tempos: readonly number[],
  ordem: OrdemTrajetoria = 4,
  inicio?: EstadoInicialTrajetoria,
): TrajetoriaPolinomial {
  const M = tempos.length;
  if (M < 1 || waypoints_W.length !== M + 1)
    throw new Error('precisa de M + 1 waypoints para M durações (M ≥ 1)');
  if (tempos.some((T) => !(T > 0))) throw new Error('durações devem ser positivas');

  const r = ordem;
  const n = 2 * r; // coeficientes por trecho
  const N = n * M; // incógnitas
  const A: number[][] = [];
  const B: number[][] = [];
  /** Adiciona uma equação: `blocos` = [trecho, linha de coeficientes] e o lado direito (x, y, z). */
  const equacao = (blocos: [number, number[]][], rhs: Vec3 = ZERO): void => {
    const linha = new Array<number>(N).fill(0);
    for (const [i, l] of blocos) for (let k = 0; k < n; k++) linha[i * n + k]! += l[k]!;
    A.push(linha);
    B.push([rhs.x, rhs.y, rhs.z]);
  };

  // Largada: posição e derivadas 1…r−1 em τ = 0 do trecho 0. Parado (zero),
  // ou o estado atual quando replanejamos em voo (Fase 5). Em τ:
  // dᵈp/dτᵈ = T₀ᵈ · dᵈp/dtᵈ.
  equacao([[0, linhaDerivada(n, 0, 0)]], waypoints_W[0]);
  const derivadasInicio = inicio ? [inicio.vel_W, inicio.acel_W, inicio.jerk_W] : [];
  for (let d = 1; d < r; d++) {
    const valor = derivadasInicio[d - 1];
    equacao([[0, linhaDerivada(n, d, 0)]], valor ? escala(valor, Math.pow(tempos[0]!, d)) : ZERO);
  }

  // Waypoints do meio: posição dos dois lados e continuidade das derivadas.
  for (let i = 1; i < M; i++) {
    const w = waypoints_W[i]!;
    equacao([[i - 1, linhaDerivada(n, 0, 1)]], w);
    equacao([[i, linhaDerivada(n, 0, 0)]], w);
    // dᵈ/dtᵈ no fim do trecho i−1 = dᵈ/dtᵈ no começo do trecho i.
    // Multiplicando por T_{i−1}ᵈ:  Dᵈp_{i−1}(1) − (T_{i−1}/T_i)ᵈ·Dᵈp_i(0) = 0.
    const razao = tempos[i - 1]! / tempos[i]!;
    for (let d = 1; d <= 2 * r - 2; d++) {
      const f = -Math.pow(razao, d);
      equacao([
        [i - 1, linhaDerivada(n, d, 1)],
        [i, linhaDerivada(n, d, 0).map((v) => v * f)],
      ]);
    }
  }

  // Chegada: posição e derivadas 1…r−1 nulas em τ = 1 do último trecho.
  equacao([[M - 1, linhaDerivada(n, 0, 1)]], waypoints_W[M]);
  for (let d = 1; d < r; d++) equacao([[M - 1, linhaDerivada(n, d, 1)]]);

  const X = resolverLinear(A, B);
  const coef = Array.from({ length: M }, (_, i) =>
    Array.from({ length: n }, (_, k) => {
      const l = X[i * n + k]!;
      return vec3(l[0]!, l[1]!, l[2]!);
    }),
  );
  return new TrajetoriaPolinomial(ordem, waypoints_W, tempos, coef);
}

/**
 * Chute inicial dos tempos: cada trecho como se fosse percorrido em linha reta
 * com perfil trapezoidal de velocidade (acelera a `aMax`, cruza a `vMax`,
 * freia), parando nas pontas. Trechos curtos nem chegam a `vMax`:
 *
 *     d ≥ vMax²/aMax:  T = d/vMax + vMax/aMax
 *     d <  vMax²/aMax:  T = 2·√(d/aMax)
 *
 * É só o ponto de partida; `ajustarAosLimites` (limites.ts) corrige depois.
 */
export function temposTrapezoidais(
  waypoints_W: readonly Vec3[],
  vMax: number,
  aMax: number,
  tMin = 0.2,
): number[] {
  const tempos: number[] = [];
  for (let i = 1; i < waypoints_W.length; i++) {
    const d = distancia(waypoints_W[i - 1]!, waypoints_W[i]!);
    const T = d >= (vMax * vMax) / aMax ? d / vMax + vMax / aMax : 2 * Math.sqrt(d / aMax);
    tempos.push(Math.max(T, tMin));
  }
  return tempos;
}
