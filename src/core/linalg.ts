/**
 * Álgebra linear mínima (decisão D2: matemática própria).
 *
 * Só o que a Fase 4 precisa: resolver A·X = B por eliminação de Gauss com
 * pivotamento parcial.
 *
 * Fase 5: o replanejamento em voo resolve muitos sistemas por segundo, com
 * algumas centenas de linhas. A matriz da trajetória é "em banda": cada
 * equação só mexe nos coeficientes de um ou dois trechos vizinhos, então
 * quase tudo longe da diagonal é zero. A eliminação aproveita isso: mede as
 * larguras da banda (kl abaixo, ku acima da diagonal) e só percorre essa
 * faixa. Com pivotamento parcial a faixa de cima pode crescer até kl + ku
 * (troca de linhas), e é até lá que vamos. Para uma matriz cheia, kl = ku =
 * n − 1 e é a eliminação de sempre. Custo: O(n·kl·(kl + ku)) em vez de O(n³).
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
  let escalaA = 1e-300;
  // Larguras da banda: kl = quanto o 1º não-zero de uma linha fica à esquerda
  // da diagonal; ku = quanto o último fica à direita.
  let kl = 0;
  let ku = 0;
  A.forEach((linha, i) => {
    let primeiro = -1;
    let ultimo = -1;
    linha.forEach((v, j) => {
      if (v === 0) return;
      escalaA = Math.max(escalaA, Math.abs(v));
      if (primeiro < 0) primeiro = j;
      ultimo = j;
    });
    if (primeiro >= 0) {
      kl = Math.max(kl, i - primeiro);
      ku = Math.max(ku, ultimo - i);
    }
  });
  const larg = Math.min(n - 1, kl + ku); // faixa de cima depois das trocas

  for (let col = 0; col < n; col++) {
    const ultimaLinha = Math.min(n - 1, col + kl);
    const ultimaColuna = Math.min(n - 1, col + larg);
    // Pivô: a linha com o maior |valor| nesta coluna (estabilidade numérica).
    let piv = col;
    for (let i = col + 1; i <= ultimaLinha; i++)
      if (Math.abs(M[i]![col]!) > Math.abs(M[piv]![col]!)) piv = i;
    if (Math.abs(M[piv]![col]!) < tolerancia * escalaA) throw new Error('matriz singular');
    [M[col], M[piv]] = [M[piv]!, M[col]!];
    const lp = M[col]!;
    // Zera a coluna abaixo do pivô (só até onde a banda vai).
    for (let i = col + 1; i <= ultimaLinha; i++) {
      const li = M[i]!;
      const f = li[col]! / lp[col]!;
      if (f === 0) continue;
      for (let k = col; k <= ultimaColuna; k++) li[k]! -= f * lp[k]!;
      for (let k = n; k < n + m; k++) li[k]! -= f * lp[k]!;
    }
  }

  // Substituição de trás para a frente.
  const X = Array.from({ length: n }, () => new Array<number>(m).fill(0));
  for (let i = n - 1; i >= 0; i--) {
    const li = M[i]!;
    for (let c = 0; c < m; c++) {
      let s = li[n + c]!;
      const fim = Math.min(n - 1, i + larg);
      for (let k = i + 1; k <= fim; k++) s -= li[k]! * X[k]![c]!;
      X[i]![c] = s / li[i]!;
    }
  }
  return X;
}
