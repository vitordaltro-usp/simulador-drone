/**
 * Buffer circular de amostras de telemetria, com capacidade fixa.
 * Cada canal é um array de números do mesmo tamanho (formato que o uPlot usa).
 */
export class Telemetria<C extends string> {
  private readonly dados: Record<C, Float64Array>;
  private inicio = 0;
  tamanho = 0;

  constructor(
    public readonly canais: readonly C[],
    public readonly capacidade: number,
  ) {
    this.dados = Object.fromEntries(canais.map((c) => [c, new Float64Array(capacidade)])) as Record<
      C,
      Float64Array
    >;
  }

  registrar(amostra: Record<C, number>): void {
    const i = (this.inicio + this.tamanho) % this.capacidade;
    for (const c of this.canais) this.dados[c][i] = amostra[c];
    if (this.tamanho < this.capacidade) this.tamanho++;
    else this.inicio = (this.inicio + 1) % this.capacidade;
  }

  /** Cópia ordenada (mais antiga primeiro) de um canal. */
  serie(canal: C): number[] {
    const saida = new Array<number>(this.tamanho);
    const d = this.dados[canal];
    for (let k = 0; k < this.tamanho; k++) saida[k] = d[(this.inicio + k) % this.capacidade] ?? 0;
    return saida;
  }

  limpar(): void {
    this.inicio = 0;
    this.tamanho = 0;
  }
}
