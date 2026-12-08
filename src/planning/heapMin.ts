/**
 * Fila de prioridade (heap binário de mínimo), a "lista aberta" do A*.
 *
 * Guarda pares (item, chave) num array organizado como árvore binária:
 * o pai do nó n está em ⌊(n−1)/2⌋ e os filhos em 2n+1 e 2n+2. A regra é
 * "todo pai é menor ou igual aos filhos", então o menor está sempre em [0].
 * Inserir e retirar custam O(log n): o elemento "sobe" ou "desce" trocando
 * de lugar com o pai/filho até a regra valer de novo.
 *
 * `menor(a, b)` decide a ordem; assim o A* pode desempatar como quiser.
 */
export class HeapMin<T> {
  private readonly dados: T[] = [];

  constructor(private readonly menor: (a: T, b: T) => boolean) {}

  get tamanho(): number {
    return this.dados.length;
  }

  inserir(item: T): void {
    const d = this.dados;
    d.push(item);
    let n = d.length - 1;
    while (n > 0) {
      const pai = (n - 1) >> 1;
      if (!this.menor(d[n]!, d[pai]!)) break;
      [d[n], d[pai]] = [d[pai]!, d[n]!];
      n = pai;
    }
  }

  /** Remove e devolve o menor; undefined se vazio. */
  retirar(): T | undefined {
    const d = this.dados;
    const topo = d[0];
    const ultimo = d.pop();
    if (d.length === 0 || ultimo === undefined) return topo;
    d[0] = ultimo;
    let n = 0;
    for (;;) {
      const e = 2 * n + 1;
      const dir = e + 1;
      let m = n;
      if (e < d.length && this.menor(d[e]!, d[m]!)) m = e;
      if (dir < d.length && this.menor(d[dir]!, d[m]!)) m = dir;
      if (m === n) break;
      [d[n], d[m]] = [d[m]!, d[n]!];
      n = m;
    }
    return topo;
  }
}
