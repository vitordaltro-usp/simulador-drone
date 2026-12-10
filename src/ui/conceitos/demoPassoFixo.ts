import { criarRng } from '../../core/rng';
import { passoRK4 } from '../../physics/integradores';
import { Acumulador } from '../../sim/relogio';
import {
  CORES,
  Tela,
  botao,
  botaoQuebrar,
  caixaMarcar,
  el,
  fmt,
  grafico,
  montarInterativo,
  slider,
  t,
} from './util';

/**
 * O laço interno de ângulo (PD com kp = 625, kd = 40, motor com atraso de
 * 20 ms) simulado de dois jeitos: com o dt do quadro da tela (passo
 * variável) e com o acumulador de passo fixo do projeto (src/sim/relogio.ts),
 * 2 ms por passo. A "tela" tem a taxa de quadros e a oscilação que você
 * escolher.
 */
export function demoPassoFixo(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 320);
  const tela = new Tela(canvas);
  const KP = 625;
  const KD = 40;
  const TAU = 0.02;
  const T = 3;
  const est = { fps: 60, jitter: 0.2, travada: false, seed: 1 };

  // estado: [φ, motor (aceleração angular), ω]; referência: 20° a partir de t = 0,2 s
  const ref = (t: number) => (t >= 0.2 ? (20 * Math.PI) / 180 : 0);
  const derivada = (x: readonly number[], u: number) => [x[2]!, (u - x[1]!) / TAU, x[1]!];

  function simular(fixo: boolean) {
    const rng = criarRng(est.seed);
    const ts: number[] = [0];
    const phis: number[] = [0];
    let x = [0, 0, 0];
    let t = 0;
    let quadro = 0;
    const acumulador = new Acumulador(0.002);
    while (t < T) {
      quadro++;
      // duração deste quadro na tela, com oscilação; um quadro de 0,5 s se a aba "travou"
      let dtQuadro = (1 / est.fps) * (1 + est.jitter * (2 * rng() - 1));
      // trava logo depois do pedido, no meio da manobra (parado, um passo grande não faz nada)
      if (est.travada && quadro === Math.round(est.fps * 0.25)) dtQuadro = 0.5;
      if (fixo) {
        const n = acumulador.passos(dtQuadro);
        for (let k = 0; k < n; k++) {
          const u = KP * (ref(t) - x[0]!) - KD * x[2]!;
          x = passoRK4(x, (y) => derivada(y, u), 0.002);
          t += 0.002;
        }
        // tempo de tela andou dtQuadro; a simulação andou n·2 ms (pode ficar para trás)
      } else {
        const u = KP * (ref(t) - x[0]!) - KD * x[2]!;
        // Euler semi-implícito com o dt do quadro, como muito jogo faz
        const d = derivada(x, u);
        const motor = x[1]! + d[1]! * dtQuadro;
        const w = x[2]! + motor * dtQuadro;
        x = [x[0]! + w * dtQuadro, motor, w];
        t += dtQuadro;
      }
      ts.push(t);
      phis.push(Math.max(-1e3, Math.min(1e3, (x[0]! * 180) / Math.PI)));
      // explodiu: para de desenhar (o resto seriam números enormes)
      if (!Number.isFinite(x[0]!) || Math.abs(x[0]!) > Math.PI / 2) break;
    }
    return { ts, phis };
  }

  function desenhar() {
    const v = simular(false);
    const f = simular(true);
    tela.limpar();
    const tRef = [0, 0.2, 0.2, T];
    const yRef = [0, 0, 20, 20];
    grafico(
      tela.ctx,
      { x: 0, y: 0, w: tela.largura, h: tela.altura },
      [
        { x: tRef, y: yRef, cor: CORES.verde, rotulo: t('pedido', 'commanded'), tracejada: true },
        {
          x: v.ts,
          y: v.phis,
          cor: CORES.vermelho,
          rotulo: t('passo = quadro da tela', 'step = screen frame'),
        },
        { x: f.ts, y: f.phis, cor: CORES.azul, rotulo: t('passo fixo de 2 ms', 'fixed 2 ms step') },
      ],
      {
        xMin: 0,
        xMax: T,
        yMin: -10,
        yMax: 45,
        rotuloX: 't (s)',
        rotuloY: t('ângulo φ (°)', 'angle φ (°)'),
      },
    );
    const explodiu = v.phis.some((p) => Math.abs(p) > 60) || v.ts[v.ts.length - 1]! < T;
    saida.innerHTML = `
      <div>${t('Tela a', 'Screen at')} ${fmt(est.fps, 0)} ${t('quadros/s: um passo de', 'frames/s: one step of')} ~${fmt(1000 / est.fps, 1)} ${t('ms por quadro.', 'ms per frame.')}</div>
      <div>${t('Passo variável:', 'Variable step:')} <b class="${explodiu ? 'aviso' : ''}">${explodiu ? t('instável, a simulação explodiu', 'unstable, the simulation blew up') : t('funcionou, mas depende da tela', 'it worked, but depends on the screen')}</b></div>
      <div>${t('Passo fixo:', 'Fixed step:')} ${fmt(Math.round(1 / est.fps / 0.002), 0)} ${t('passos de 2 ms por quadro, sempre a mesma resposta.', '2 ms steps per frame, always the same response.')}${est.travada ? t(' No quadro travado, o acumulador só aceita 0,1 s: a simulação fica um pouco para trás, mas não quebra.', ' On the stuck frame, the accumulator only accepts 0.1 s: the simulation falls slightly behind, but does not break.') : ''}</div>`;
  }

  const sFps = slider(controles, {
    rotulo: t('Quadros por segundo da tela', 'Screen frames per second'),
    min: 10,
    max: 144,
    passo: 1,
    valor: est.fps,
    formato: (v) => v.toFixed(0),
    aoMudar: (v) => ((est.fps = v), desenhar()),
  });
  slider(controles, {
    rotulo: t('Oscilação do tempo de quadro', 'Frame time jitter'),
    min: 0,
    max: 0.8,
    passo: 0.05,
    valor: est.jitter,
    formato: (v) => `± ${fmt(v * 100, 0)} %`,
    aoMudar: (v) => ((est.jitter = v), desenhar()),
  });
  const cTrava = caixaMarcar(
    controles,
    t('Um quadro travado de 0,5 s (no meio da manobra)', 'One 0.5 s stuck frame (mid-maneuver)'),
    est.travada,
    (v) => {
      est.travada = v;
      desenhar();
    },
  );
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Outra sequência de quadros', 'Another frame sequence'), () => {
    est.seed++;
    desenhar();
  });
  botaoQuebrar(botoes, t('Computador lento (20 qps)', 'Slow computer (20 fps)'), () => {
    sFps.valor = 20;
  });
  botaoQuebrar(botoes, t('Aba em segundo plano', 'Background tab'), () => {
    sFps.valor = 60;
    cTrava.checked = true;
    est.travada = true;
    desenhar();
  });
  tela.aoRedimensionar = desenhar;
  desenhar();
}
