/**
 * Acumulador de passo fixo ("Fix Your Timestep!", G. Fiedler).
 *
 * A tela roda a ~60 Hz com intervalos irregulares; a física roda em passos
 * fixos. A cada quadro, somamos o tempo real decorrido e executamos quantos
 * passos inteiros couberem. O resto fica guardado para o próximo quadro.
 *
 * Se a aba ficou em segundo plano, o tempo decorrido pode ser enorme. Em vez
 * de tentar "recuperar" minutos de física, limitamos o que entra por quadro.
 */
export class Acumulador {
  private sobra = 0;

  constructor(
    public readonly dt: number,
    /** tempo máximo aceito por quadro, s */
    public readonly maxPorQuadro = 0.1,
  ) {}

  /** Quantos passos fixos executar para `decorrido` segundos de tempo simulado. */
  passos(decorrido: number): number {
    this.sobra += Math.min(Math.max(decorrido, 0), this.maxPorQuadro);
    const n = Math.floor(this.sobra / this.dt + 1e-9);
    this.sobra -= n * this.dt;
    return n;
  }

  reiniciar(): void {
    this.sobra = 0;
  }
}
