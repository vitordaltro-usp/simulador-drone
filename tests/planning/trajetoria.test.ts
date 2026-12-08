import { describe, expect, it } from 'vitest';
import { resolverLinear } from '../../src/core/linalg';
import { distancia, norma, vec3, type Vec3 } from '../../src/core/vec3';
import {
  gerarTrajetoria,
  temposTrapezoidais,
  TrajetoriaPolinomial,
  type OrdemTrajetoria,
} from '../../src/planning/trajetoria';

const W: Vec3[] = [vec3(0, 0, 1), vec3(2, 0, 1.5), vec3(2.5, 2, 1), vec3(0, 3, 0.8)];
const T = [1.5, 1.2, 2];

describe('trajetória de um trecho só (fórmulas fechadas conhecidas)', () => {
  // Parado → parado em 1 s, de 0 a 1: minimum jerk = 10τ³ − 15τ⁴ + 6τ⁵,
  // minimum snap = 35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷.
  const casos: [OrdemTrajetoria, (t: number) => number][] = [
    [3, (t) => 10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5],
    [4, (t) => 35 * t ** 4 - 84 * t ** 5 + 70 * t ** 6 - 20 * t ** 7],
  ];
  for (const [ordem, f] of casos) {
    it(`ordem ${ordem}`, () => {
      const tr = gerarTrajetoria([vec3(0, 0, 0), vec3(1, 2, -1)], [1], ordem);
      for (let t = 0; t <= 1; t += 0.05) {
        const p = tr.derivada(t, 0);
        expect(p.x).toBeCloseTo(f(t), 10);
        expect(p.y).toBeCloseTo(2 * f(t), 10);
        expect(p.z).toBeCloseTo(-f(t), 10);
      }
    });
  }

  it('esticar o tempo para T: mesma forma, velocidade ÷ T', () => {
    const t1 = gerarTrajetoria([vec3(0, 0, 0), vec3(1, 0, 0)], [1]);
    const t3 = gerarTrajetoria([vec3(0, 0, 0), vec3(1, 0, 0)], [3]);
    expect(t3.derivada(1.5, 0).x).toBeCloseTo(t1.derivada(0.5, 0).x, 12);
    expect(t3.derivada(1.5, 1).x).toBeCloseTo(t1.derivada(0.5, 1).x / 3, 12);
    expect(t3.derivada(1.5, 2).x).toBeCloseTo(t1.derivada(0.5, 2).x / 9, 12);
  });
});

describe.each([3, 4] as const)('trajetória com vários trechos, ordem %i', (ordem) => {
  const tr = gerarTrajetoria(W, T, ordem);

  it('passa por cada waypoint no instante certo', () => {
    W.forEach((w, i) => {
      const t = i < T.length ? tr.inicios[i]! : tr.duracao;
      expect(distancia(tr.derivada(t, 0), w)).toBeLessThan(1e-9);
    });
    expect(tr.duracao).toBeCloseTo(4.7, 12);
  });

  it('começa e termina parada (derivadas 1…r−1 nulas)', () => {
    for (let d = 1; d < ordem; d++) {
      expect(norma(tr.derivada(0, d))).toBeLessThan(1e-9);
      expect(norma(tr.derivada(tr.duracao, d))).toBeLessThan(1e-9);
    }
  });

  it('derivadas 1…2r−2 contínuas nas emendas', () => {
    for (let i = 1; i < T.length; i++) {
      for (let d = 1; d <= 2 * ordem - 2; d++) {
        // lado esquerdo: polinômio do trecho i−1 em τ = 1; direito: trecho i em τ = 0
        const esq = derivadaNoTrecho(tr, i - 1, 1, d);
        const dir = derivadaNoTrecho(tr, i, 0, d);
        expect(distancia(esq, dir)).toBeLessThan(1e-7 * (1 + norma(esq)));
      }
    }
  });

  it('é ótima: mexer nas derivadas dos waypoints do meio só aumenta o custo', () => {
    // Construção independente: cada trecho como polinômio de Hermite que
    // casa posição e derivadas 1…r−1 nas duas pontas. Com as derivadas dos
    // waypoints do meio iguais às da solução, recupera a mesma trajetória;
    // mexendo nelas (qualquer direção), o custo J tem de subir, e de forma
    // simétrica (gradiente nulo, J quadrático).
    const J0 = tr.custo();
    const base = hermite(tr, ordem, () => vec3(0, 0, 0));
    expect(base.custo()).toBeCloseTo(J0, 6);
    for (let i = 1; i < T.length; i++) {
      for (let d = 1; d < ordem; d++) {
        for (const eixo of ['x', 'y', 'z'] as const) {
          const delta = (s: number) => (ii: number, dd: number) =>
            ii === i && dd === d
              ? vec3(eixo === 'x' ? s : 0, eixo === 'y' ? s : 0, eixo === 'z' ? s : 0)
              : vec3(0, 0, 0);
          const Jmais = hermite(tr, ordem, delta(0.05)).custo();
          const Jmenos = hermite(tr, ordem, delta(-0.05)).custo();
          expect(Jmais).toBeGreaterThan(J0);
          expect(Jmenos).toBeGreaterThan(J0);
          expect(Math.abs(Jmais - Jmenos)).toBeLessThan(1e-6 * J0);
        }
      }
    }
  });
});

describe('temposTrapezoidais', () => {
  it('trecho longo cruza em vMax; curto fica em 2√(d/a)', () => {
    const t = temposTrapezoidais([vec3(0, 0, 0), vec3(10, 0, 0), vec3(10, 0.5, 0)], 2, 4);
    expect(t[0]).toBeCloseTo(10 / 2 + 2 / 4, 12);
    expect(t[1]).toBeCloseTo(2 * Math.sqrt(0.5 / 4), 12);
  });
});

it('rejeita entradas inválidas', () => {
  expect(() => gerarTrajetoria([vec3(0, 0, 0)], [])).toThrow();
  expect(() => gerarTrajetoria([vec3(0, 0, 0), vec3(1, 0, 0)], [0])).toThrow();
});

// ------------------------------------------------------------------ apoio

/** d-ésima derivada (em t) do polinômio do trecho i avaliado em τ, sem saturar no trecho vizinho. */
function derivadaNoTrecho(tr: TrajetoriaPolinomial, i: number, tau: number, d: number): Vec3 {
  const c = tr.coef[i]!;
  let x = 0;
  let y = 0;
  let z = 0;
  for (let k = d; k < c.length; k++) {
    let f = 1;
    for (let m = 0; m < d; m++) f *= k - m;
    const p = f * tau ** (k - d);
    x += p * c[k]!.x;
    y += p * c[k]!.y;
    z += p * c[k]!.z;
  }
  const s = tr.tempos[i]! ** -d;
  return vec3(x * s, y * s, z * s);
}

/**
 * Trajetória por trechos de Hermite: posição e derivadas 1…r−1 da solução
 * `tr` em cada waypoint, somadas a `delta(waypoint, ordem da derivada)`.
 */
function hermite(
  tr: TrajetoriaPolinomial,
  r: OrdemTrajetoria,
  delta: (i: number, d: number) => Vec3,
): TrajetoriaPolinomial {
  const n = 2 * r;
  const M = tr.trechos;
  // derivadas da solução em cada waypoint (em t)
  const dados = (i: number, d: number): Vec3 => {
    const v = i < M ? derivadaNoTrecho(tr, i, 0, d) : derivadaNoTrecho(tr, M - 1, 1, d);
    const e = delta(i, d);
    return vec3(v.x + e.x, v.y + e.y, v.z + e.z);
  };
  const coef: Vec3[][] = [];
  for (let i = 0; i < M; i++) {
    const Ti = tr.tempos[i]!;
    const A: number[][] = [];
    const B: number[][] = [];
    for (const [tau, w] of [
      [0, i],
      [1, i + 1],
    ] as const) {
      for (let d = 0; d < r; d++) {
        const l = new Array<number>(n).fill(0);
        for (let k = d; k < n; k++) {
          let f = 1;
          for (let m = 0; m < d; m++) f *= k - m;
          l[k] = tau === 0 ? (k === d ? f : 0) : f;
        }
        A.push(l);
        const v = dados(w, d);
        const s = Ti ** d; // derivada em τ = Tᵈ · derivada em t
        B.push([v.x * s, v.y * s, v.z * s]);
      }
    }
    const X = resolverLinear(A, B);
    coef.push(X.map((l) => vec3(l[0]!, l[1]!, l[2]!)));
  }
  return new TrajetoriaPolinomial(r, tr.waypoints_W, tr.tempos, coef);
}

describe('largada em movimento (Fase 5)', () => {
  const inicio = { vel_W: vec3(1, -0.5, 0.2), acel_W: vec3(0.5, 1, 0), jerk_W: vec3(-2, 0, 1) };
  for (const ordem of [3, 4] as OrdemTrajetoria[]) {
    it(`ordem ${ordem}: começa com a velocidade, aceleração (e jerk) pedidos e termina parada`, () => {
      const tr = gerarTrajetoria(W, T, ordem, inicio);
      expect(distancia(tr.derivada(0, 0), W[0]!)).toBeLessThan(1e-9);
      expect(distancia(tr.derivada(0, 1), inicio.vel_W)).toBeLessThan(1e-9);
      expect(distancia(tr.derivada(0, 2), inicio.acel_W)).toBeLessThan(1e-9);
      if (ordem === 4) expect(distancia(tr.derivada(0, 3), inicio.jerk_W)).toBeLessThan(1e-9);
      expect(norma(tr.derivada(tr.duracao, 1))).toBeLessThan(1e-9);
      expect(distancia(tr.derivada(tr.duracao, 0), W[3]!)).toBeLessThan(1e-9);
    });
  }

  it('estado inicial zero = largada parada (mesmo polinômio)', () => {
    const z = vec3(0, 0, 0);
    const a = gerarTrajetoria(W, T, 4);
    const b = gerarTrajetoria(W, T, 4, { vel_W: z, acel_W: z, jerk_W: z });
    for (let t = 0; t <= a.duracao; t += 0.1)
      expect(distancia(a.derivada(t, 0), b.derivada(t, 0))).toBeLessThan(1e-12);
  });
});
