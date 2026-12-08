/**
 * Álgebra linear mínima (decisão D2: matemática própria).
 *
 * Só o que a Fase 4 precisa: resolver A·X = B por eliminação de Gauss com
 * pivotamento parcial. As matrizes da trajetória têm no máximo algumas
 * centenas de linhas, então a versão densa O(n³) basta (≈ 1 ms para n = 200).
 */

/**
 * Resolve A·X = B. `A` é n×n (array de linhas) e `B` é n×m (m lados direitos
 * de uma vez, um por eixo x, y, z). Não altera os argumentos.
 * Lança erro se A for singular (pivô menor que `tolerancia` × maior elemento).
 */
export function resolverLinear(
  A: readonly (readonly number[])[],
  B: readonly (readonly number[])[],
  tolerancia = 1e-12,
): number[][] {
  const n = A.length;
  const m = B[0]?.length ?? 0;
  if (B.length !== n || A.some((l) => l.length !== n)) throw new Error('dimensões incompatíveis');
  // Matriz aumentada [A | B], copiada.
  const M = A.map((linha, i) => [...linha, ...B[i]!]);
  const escalaA = Math.max(1e-300, ...A.flat().map(Math.abs));

  for (let col = 0; col < n; col++) {
    // Pivô: a linha com o maior |valor| nesta coluna (estabilidade numérica).
    let piv = col;
    for (let i = col + 1; i < n; i++) if (Math.abs(M[i]![col]!) > Math.abs(M[piv]![col]!)) piv = i;
    if (Math.abs(M[piv]![col]!) < tolerancia * escalaA) throw new Error('matriz singular');
    [M[col], M[piv]] = [M[piv]!, M[col]!];
    const lp = M[col]!;
    // Zera a coluna abaixo do pivô.
    for (let i = col + 1; i < n; i++) {
      const li = M[i]!;
      const f = li[col]! / lp[col]!;
      if (f === 0) continue;
      for (let k = col; k < n + m; k++) li[k]! -= f * lp[k]!;
    }
  }

  // Substituição de trás para a frente.
  const X = Array.from({ length: n }, () => new Array<number>(m).fill(0));
  for (let i = n - 1; i >= 0; i--) {
    const li = M[i]!;
    for (let c = 0; c < m; c++) {
      let s = li[n + c]!;
      for (let k = i + 1; k < n; k++) s -= li[k]! * X[k]![c]!;
      X[i]![c] = s / li[i]!;
    }
  }
  return X;
}
