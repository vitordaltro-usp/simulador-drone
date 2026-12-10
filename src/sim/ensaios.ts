import { vec3, type Vec3 } from '../core/vec3';
import { estadoHover } from '../physics/quadricoptero';
import { cenarioLabirinto } from '../world/cenario';
import { EpisodioConhecido } from './benchmark';
import { Simulador3D } from './simulador3d';

/**
 * Ensaios de controle da seção 9 do escopo (Fase 7):
 *
 *   resposta a degrau   o drone pairando a 1 m recebe um alvo 1 m ao lado
 *                       (ou acima) e medimos sobressinal, tempo de subida,
 *                       tempo de acomodação e erro em regime;
 *   robustez            o mesmo controlador (que acredita na massa nominal)
 *                       voa com massa real ±20% e com vento constante.
 *
 * O controlador NÃO é reajustado em nenhum ensaio: é o padrão da Fase 2.
 */

export type EixoDegrau = 'x' | 'z';

export interface ResultadoDegrau {
  eixo: EixoDegrau;
  amplitude: number;
  fatorMassa: number;
  vento: number;
  /** (pico − alvo) / amplitude, % (0 se não passou do alvo) */
  sobressinal: number;
  /** de 10% a 90% da amplitude, s */
  tempoSubida: number;
  /** a partir do degrau, até ficar para sempre a menos de 5% da amplitude do alvo, s */
  tempoAcomodacao: number;
  /** |erro| médio no último 1 s, m */
  erroRegime: number;
  /** série a 50 Hz para desenhar: tempo desde o degrau, posição no eixo, alvo */
  t: number[];
  y: number[];
  ref: number[];
}

const FAIXA_ACOMODACAO = 0.05;

/**
 * Degrau no modo posição. O drone começa pairando em (0, 0, 1), espera
 * `assentar` s (para o integrador absorver massa errada e vento) e então o
 * alvo pula `amplitude` m no eixo pedido.
 */
export function respostaDegrau(
  eixo: EixoDegrau,
  opcoes: { amplitude?: number; fatorMassa?: number; vento?: number; duracao?: number } = {},
): ResultadoDegrau {
  const { amplitude = 1, fatorMassa = 1, vento = 0, duracao = 6 } = opcoes;
  const sim = new Simulador3D();
  const p = sim.config.parametros;
  sim.config.parametros = { ...p, massa: p.massa * fatorMassa };
  sim.vento_W = vec3(vento, 0, 0);
  const inicio = vec3(0, 0, 1);
  sim.reiniciar(estadoHover(inicio, sim.config.parametrosControle));
  sim.alvo = { pos_W: inicio, psi: 0 };
  const assentar = 4;
  while (sim.tempo < assentar) sim.passo();

  const alvo: Vec3 = eixo === 'x' ? vec3(amplitude, 0, 1) : vec3(0, 0, 1 + amplitude);
  sim.alvo = { pos_W: alvo, psi: 0 };
  const y0 = eixo === 'x' ? sim.estado.pos_W.x : sim.estado.pos_W.z;
  const yAlvo = eixo === 'x' ? alvo.x : alvo.z;
  const t: number[] = [];
  const y: number[] = [];
  const ref: number[] = [];
  let pico = -Infinity;
  let t10 = NaN;
  let t90 = NaN;
  let ultimoFora = 0;
  const t0 = sim.tempo;
  while (sim.tempo - t0 < duracao) {
    sim.passo();
    const tt = sim.tempo - t0;
    const yy = eixo === 'x' ? sim.estado.pos_W.x : sim.estado.pos_W.z;
    pico = Math.max(pico, yy);
    const frac = (yy - y0) / amplitude;
    if (Number.isNaN(t10) && frac >= 0.1) t10 = tt;
    if (Number.isNaN(t90) && frac >= 0.9) t90 = tt;
    if (Math.abs(yy - yAlvo) > FAIXA_ACOMODACAO * amplitude) ultimoFora = tt;
    if (sim.passos % 10 === 0) {
      t.push(tt);
      y.push(yy);
      ref.push(yAlvo);
    }
  }
  const nFinal = Math.min(y.length, 50); // último 1 s a 50 Hz
  const ultimos = y.slice(-nFinal);
  const erroRegime = ultimos.reduce((s, v) => s + Math.abs(v - yAlvo), 0) / Math.max(1, nFinal);
  return {
    eixo,
    amplitude,
    fatorMassa,
    vento,
    sobressinal: Math.max(0, ((pico - yAlvo) / amplitude) * 100),
    tempoSubida: t90 - t10,
    tempoAcomodacao: ultimoFora,
    erroRegime,
    t,
    y,
    ref,
  };
}

export interface ResultadoRobustez {
  fatorMassa: number;
  /** vento constante para leste, m/s */
  vento: number;
  resultado: string;
  tempo: number;
  /** erro de seguimento da trajetória, m */
  erroRms: number;
  erroMax: number;
}

/**
 * Voo da Fase 4 (trajetória minimum snap) no labirinto com massa e vento
 * diferentes do que o controlador acredita.
 */
export function vooRobustez(fatorMassa: number, vento: number): ResultadoRobustez {
  const ep = new EpisodioConhecido(cenarioLabirinto(), 60, {
    fatorMassa,
    vento_W: vec3(vento, 0, 0),
  });
  while (!ep.terminou) ep.passo();
  return {
    fatorMassa,
    vento,
    resultado: ep.resultado,
    tempo: ep.sim.tempo,
    erroRms: Math.sqrt(ep.erroQuad / Math.max(1, ep.amostrasErro)),
    erroMax: ep.erroMax,
  };
}

/**
 * Grade do ensaio de robustez: ±20% de massa e vento até 4 m/s, que o escopo
 * pede, mais uma coluna e duas linhas além disso, para ver onde quebra.
 */
export const MASSAS_ROBUSTEZ = [0.6, 0.8, 1, 1.2, 1.4] as const;
export const VENTOS_ROBUSTEZ = [0, 2, 4, 6] as const;
