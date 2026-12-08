import { saturar } from '../physics/planar';

/**
 * PID de uma variável, discreto, com saturação na saída e anti-windup.
 *
 *   u = kp · e + ki · ∫e dt + kd · (ḋref − ḋmedido)
 *
 * O termo derivativo usa a DERIVADA MEDIDA (velocidade do estado) em vez de
 * derivar o erro numericamente. Isso evita o "chute derivativo" quando a
 * referência pula (o mouse anda) e dispensa filtro, porque a velocidade vem
 * limpa da simulação (estado perfeito, decisão D10).
 *
 * Anti-windup por integração condicional ("clamping"): quando a saída está
 * saturada e o erro empurra ainda mais para a saturação, o integrador para de
 * acumular. Sem isso, o integrador "carrega" durante a saturação e depois
 * causa um sobressinal enorme. Dá para desligar e ver acontecer.
 */
export interface GanhosPID {
  kp: number;
  ki: number;
  kd: number;
}

export interface OpcoesPID {
  /** limite da saída (simétrico se só `max` for dado) */
  min: number;
  max: number;
  /** limite do valor acumulado no integrador (em unidades da saída) */
  limiteIntegral: number;
  antiWindup: boolean;
}

export class PID {
  /** contribuição atual do integrador, ki · ∫e dt, em unidades da saída */
  integral = 0;
  /** true se a última saída foi cortada pelos limites */
  saturado = false;

  constructor(
    public ganhos: GanhosPID,
    public opcoes: OpcoesPID,
  ) {}

  reiniciar(): void {
    this.integral = 0;
    this.saturado = false;
  }

  /**
   * @param erro        referência − medida
   * @param erroDerivada derivada da referência − derivada medida
   * @param dt          intervalo desde a última chamada, s
   */
  atualizar(erro: number, erroDerivada: number, dt: number): number {
    const { kp, ki, kd } = this.ganhos;
    const { min, max, limiteIntegral, antiWindup } = this.opcoes;

    const semIntegral = kp * erro + kd * erroDerivada;
    const incremento = ki * erro * dt;
    const candidata = semIntegral + this.integral + incremento;

    // Integração condicional: só acumula se isso não aprofundar a saturação.
    const empurraParaCima = candidata > max && incremento > 0;
    const empurraParaBaixo = candidata < min && incremento < 0;
    if (!antiWindup || !(empurraParaCima || empurraParaBaixo)) {
      this.integral += incremento;
    }
    if (antiWindup) {
      this.integral = saturar(this.integral, -limiteIntegral, limiteIntegral);
    }

    const bruta = semIntegral + this.integral;
    const saida = saturar(bruta, min, max);
    this.saturado = saida !== bruta;
    return saida;
  }
}
