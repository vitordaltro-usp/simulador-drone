import { describe, expect, it } from 'vitest';
import { resolverLinear } from '../../src/core/linalg';
import { criarRng } from '../../src/core/rng';

describe('resolverLinear', () => {
  it('resolve um sistema 3×3 conhecido', () => {
    // 2x + y − z = 8; −3x − y + 2z = −11; −2x + y + 2z = −3  →  (2, 3, −1)
    const X = resolverLinear(
      [
        [2, 1, -1],
        [-3, -1, 2],
        [-2, 1, 2],
      ],
      [[8], [-11], [-3]],
    );
    expect(X.map((l) => l[0])).toEqual([2, 3, -1].map((v) => expect.closeTo(v, 12)));
  });

  it('precisa de pivotamento (zero na diagonal) e aceita vários lados direitos', () => {
    const X = resolverLinear(
      [
        [0, 1],
        [1, 0],
      ],
      [
        [1, 2],
        [3, 4],
      ],
    );
    expect(X).toEqual([
      [3, 4],
      [1, 2],
    ]);
  });

  it('A·X = B para uma matriz aleatória 40×40', () => {
    const rng = criarRng(3);
    const n = 40;
    const A = Array.from({ length: n }, () => Array.from({ length: n }, () => rng() - 0.5));
    const x = Array.from({ length: n }, () => rng());
    const b = A.map((l) => [l.reduce((s, a, k) => s + a * x[k]!, 0)]);
    const X = resolverLinear(A, b);
    X.forEach((l, i) => expect(l[0]).toBeCloseTo(x[i]!, 9));
  });

  it('acusa matriz singular', () => {
    expect(() =>
      resolverLinear(
        [
          [1, 2],
          [2, 4],
        ],
        [[1], [2]],
      ),
    ).toThrow('singular');
  });
});
