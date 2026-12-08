import { ControladorCascata, type Referencia } from '../control/cascata';
import { aplicarChao } from '../physics/chao';
import { passo, type NomeIntegrador } from '../physics/integradores';
import {
  CRAZYFLIE,
  derivada,
  deVetor,
  estadoInicial,
  forcaETorque,
  paraVetor,
  type EstadoPlanar,
  type ParametrosPlanar,
} from '../physics/planar';

/**
 * Laço de simulação da Fase 1, sem navegador: dá para rodar em teste,
 * "headless" e mais rápido que o tempo real.
 *
 * Taxas (inspiradas no PX4, seção 3 do escopo):
 *   física           500 Hz (passo base)
 *   laço de ângulo   250 Hz (a cada 2 passos)
 *   laço de posição  100 Hz (a cada 5 passos)
 * Entre duas atualizações, o comando anterior fica valendo.
 */
export const FREQ_FISICA = 500;
export const DIVISOR_ANGULO = 2;
export const DIVISOR_POSICAO = 5;

export interface ConfigSimulador {
  /** parâmetros REAIS do drone, usados pela física */
  parametros: ParametrosPlanar;
  /**
   * parâmetros que o CONTROLADOR acha que o drone tem (modelo nominal).
   * Diferenças entre os dois simulam erro de modelo, como uma carga extra.
   */
  parametrosControle: ParametrosPlanar;
  integrador: NomeIntegrador;
}

export const CANAIS = [
  't',
  'y',
  'z',
  'yRef',
  'zRef',
  'phi',
  'phiRef',
  'fEsq',
  'fDir',
  'fMax',
] as const;
export type Canal = (typeof CANAIS)[number];

export class SimuladorPlanar {
  readonly dt = 1 / FREQ_FISICA;
  tempo = 0;
  passos = 0;
  estado: EstadoPlanar;
  noChao = true;
  referencia: Referencia = { y: 0, z: 1 };
  readonly controle = new ControladorCascata();
  /** força externa extra (empurrão, vento), N, aplicada em y e z */
  perturbacao = { y: 0, z: 0 };
  private perturbacaoAte = 0;

  constructor(
    public config: ConfigSimulador = {
      parametros: { ...CRAZYFLIE },
      parametrosControle: { ...CRAZYFLIE },
      integrador: 'rk4',
    },
    inicial: EstadoPlanar = estadoInicial(),
  ) {
    this.estado = { ...inicial };
  }

  reiniciar(inicial: EstadoPlanar = estadoInicial()): void {
    this.estado = { ...inicial };
    this.tempo = 0;
    this.passos = 0;
    this.noChao = inicial.z <= 0;
    this.perturbacao = { y: 0, z: 0 };
    this.controle.reiniciar();
  }

  /** Aplica uma força externa constante por `duracao` segundos. */
  empurrar(fy: number, fz: number, duracao: number): void {
    this.perturbacao = { y: fy, z: fz };
    this.perturbacaoAte = this.tempo + duracao;
  }

  /** Avança um passo fixo de física (e os controladores, quando for a vez deles). */
  passo(): void {
    const p = this.config.parametros;
    const pc = this.config.parametrosControle;
    if (this.passos % DIVISOR_POSICAO === 0) {
      this.controle.atualizarPosicao(this.estado, this.referencia, pc, this.dt * DIVISOR_POSICAO);
    }
    if (this.passos % DIVISOR_ANGULO === 0) {
      this.controle.atualizarAngulo(this.estado, pc, this.dt * DIVISOR_ANGULO);
    }

    const { fEsq, fDir } = this.controle.comandos;
    const { F, M } = forcaETorque({ fEsq, fDir }, p);
    if (this.tempo >= this.perturbacaoAte) this.perturbacao = { y: 0, z: 0 };
    const ext = this.perturbacao;
    const f = (x: readonly number[]) => {
      const d = derivada([...x], F, M, p);
      d[3] = (d[3] ?? 0) + ext.y / p.massa;
      d[4] = (d[4] ?? 0) + ext.z / p.massa;
      return d;
    };
    const novo = deVetor(passo(this.config.integrador, paraVetor(this.estado), f, this.dt));
    const chao = aplicarChao(novo);
    this.estado = chao.estado;
    this.noChao = chao.noChao;
    this.tempo += this.dt;
    this.passos++;
  }

  /** Executa `n` passos. */
  avancar(n: number): void {
    for (let i = 0; i < n; i++) this.passo();
  }

  amostra(): Record<Canal, number> {
    const c = this.controle.comandos;
    return {
      t: this.tempo,
      y: this.estado.y,
      z: this.estado.z,
      yRef: this.referencia.y,
      zRef: this.referencia.z,
      phi: this.estado.phi,
      phiRef: c.phiRef,
      fEsq: c.fEsq,
      fDir: c.fDir,
      fMax: this.config.parametros.empuxoMaxRotor,
    };
  }
}
