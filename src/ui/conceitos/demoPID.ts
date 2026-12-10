import { PID } from '../../control/pid';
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
  type Slider,
} from './util';

const G = 9.81;

/**
 * PID do núcleo (src/control/pid.ts) segurando a ALTURA de um drone que só
 * sobe e desce (1D). O PID calcula a aceleração pedida; o empuxo é
 * m_modelo·(g + a). Se a massa real for maior (carga extra), sobra erro.
 */
export function demoPID(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 360);
  const tela = new Tela(canvas);
  const est = { kp: 16, ki: 0, kd: 8, carga: 0, acelMax: 8, antiWindup: true };
  const T = 8;
  const dt = 0.002;

  function simular() {
    const pid = new PID(
      { kp: est.kp, ki: est.ki, kd: est.kd },
      { min: -est.acelMax, max: est.acelMax, limiteIntegral: 6, antiWindup: est.antiWindup },
    );
    const mModelo = 0.027;
    const mReal = mModelo * (1 + est.carga / 100);
    let z = 0;
    let v = 0;
    const t: number[] = [];
    const zs: number[] = [];
    const ref: number[] = [];
    const termos = { p: [] as number[], i: [] as number[], d: [] as number[], u: [] as number[] };
    // Começa já pairando em z = 0 (equilíbrio com a carga) e o alvo pula para 1 m em t = 0,5 s.
    for (let n = 0; n * dt <= T; n++) {
      const tn = n * dt;
      const r = tn < 0.5 ? 0 : 1;
      const erro = r - z;
      const a = pid.atualizar(erro, -v, dt);
      const empuxo = mModelo * (G + a);
      const acel = empuxo / mReal - G;
      v += acel * dt;
      z += v * dt;
      if (n % 10 === 0) {
        t.push(tn);
        zs.push(z);
        ref.push(r);
        termos.p.push(est.kp * erro);
        termos.i.push(pid.integral);
        termos.d.push(-est.kd * v);
        termos.u.push(a);
      }
      // Sem carga, começa em equilíbrio. Com carga, o drone cai um pouco antes do degrau (é o erro).
    }
    return { t, zs, ref, termos };
  }

  function metricas(t: number[], z: number[]) {
    let pico = -Infinity;
    for (let i = 0; i < t.length; i++) if (t[i]! >= 0.5) pico = Math.max(pico, z[i]!);
    const overshoot = Math.max(0, (pico - 1) * 100);
    let acomodacao = NaN;
    for (let i = t.length - 1; i >= 0; i--) {
      if (Math.abs(z[i]! - 1) > 0.02) {
        acomodacao = i === t.length - 1 ? NaN : t[i + 1]! - 0.5;
        break;
      }
    }
    const erroFinal = 1 - z[z.length - 1]!;
    return { overshoot, acomodacao, erroFinal };
  }

  function desenhar() {
    const { t, zs, ref, termos } = simular();
    tela.limpar();
    const h = tela.altura;
    grafico(
      tela.ctx,
      { x: 0, y: 0, w: tela.largura, h: h * 0.58 },
      [
        { x: t, y: ref, cor: CORES.verde, rotulo: 'alvo', tracejada: true },
        { x: t, y: zs, cor: CORES.azul, rotulo: 'altura z' },
      ],
      { xMin: 0, xMax: T, yMin: -0.6, yMax: 2, rotuloY: 'altura (m)' },
    );
    grafico(
      tela.ctx,
      { x: 0, y: h * 0.58, w: tela.largura, h: h * 0.42 },
      [
        { x: t, y: termos.p, cor: CORES.vermelho, rotulo: 'P' },
        { x: t, y: termos.i, cor: CORES.roxo, rotulo: 'I' },
        { x: t, y: termos.d, cor: CORES.amarelo, rotulo: 'D' },
        { x: t, y: termos.u, cor: CORES.claro, rotulo: 'saída (saturada)' },
      ],
      {
        xMin: 0,
        xMax: T,
        yMin: -Math.max(12, est.acelMax * 1.3),
        yMax: Math.max(12, est.acelMax * 1.3),
        rotuloX: 't (s)',
        rotuloY: 'aceleração pedida (m/s²)',
        linhasY: [
          { y: est.acelMax, cor: '#5b6470' },
          { y: -est.acelMax, cor: '#5b6470' },
        ],
      },
    );
    const m = metricas(t, zs);
    saida.innerHTML = `
      <div>Sobressinal: <b>${fmt(m.overshoot, 1)} %</b></div>
      <div>Tempo de acomodação (±2 cm): <b>${Number.isNaN(m.acomodacao) ? 'não acomodou' : fmt(m.acomodacao, 2) + ' s'}</b></div>
      <div>Erro no fim: <b>${fmt(m.erroFinal * 100, 1)} cm</b></div>
      <div class="nota">ωn = √kp = ${fmt(Math.sqrt(est.kp), 2)} rad/s, ζ = kd/(2√kp) = ${est.kp > 0 ? fmt(est.kd / (2 * Math.sqrt(est.kp)), 2) : '–'}</div>`;
  }

  const sl: Record<string, Slider> = {};
  const mudar = (campo: 'kp' | 'ki' | 'kd' | 'carga' | 'acelMax') => (v: number) => {
    est[campo] = v;
    desenhar();
  };
  sl.kp = slider(controles, {
    rotulo: 'kp (proporcional)',
    min: 0,
    max: 80,
    passo: 0.5,
    valor: est.kp,
    formato: (v) => fmt(v, 1),
    aoMudar: mudar('kp'),
  });
  sl.ki = slider(controles, {
    rotulo: 'ki (integral)',
    min: 0,
    max: 40,
    passo: 0.5,
    valor: est.ki,
    formato: (v) => fmt(v, 1),
    aoMudar: mudar('ki'),
  });
  sl.kd = slider(controles, {
    rotulo: 'kd (derivativo)',
    min: 0,
    max: 20,
    passo: 0.1,
    valor: est.kd,
    formato: (v) => fmt(v, 1),
    aoMudar: mudar('kd'),
  });
  sl.carga = slider(controles, {
    rotulo: 'Carga extra',
    min: 0,
    max: 50,
    passo: 1,
    valor: est.carga,
    formato: (v) => `${v.toFixed(0)} %`,
    aoMudar: mudar('carga'),
  });
  sl.acelMax = slider(controles, {
    rotulo: 'Limite da saída',
    min: 1,
    max: 20,
    passo: 0.5,
    valor: est.acelMax,
    formato: (v) => `${fmt(v, 1)} m/s²`,
    aoMudar: mudar('acelMax'),
  });
  const aw = caixaMarcar(controles, 'Anti-windup', est.antiWindup, (v) => {
    est.antiWindup = v;
    desenhar();
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  const definir = (v: Partial<typeof est>) => {
    for (const [k, x] of Object.entries(v)) {
      if (k === 'antiWindup') {
        aw.checked = x as boolean;
        est.antiWindup = x as boolean;
      } else sl[k]!.valor = x as number;
    }
    desenhar();
  };
  botao(botoes, 'Padrão do projeto', () =>
    definir({ kp: 16, ki: 0, kd: 8, carga: 0, acelMax: 8, antiWindup: true }),
  );
  botaoQuebrar(botoes, 'Sem freio (kd = 0)', () => definir({ kp: 16, ki: 0, kd: 0, carga: 0 }));
  botaoQuebrar(botoes, 'Carga sem integrador', () => definir({ kp: 16, ki: 0, kd: 8, carga: 30 }));
  botao(botoes, 'Carga com integrador', () => definir({ kp: 16, ki: 8, kd: 8, carga: 30 }));
  botaoQuebrar(botoes, 'Windup', () =>
    definir({ kp: 16, ki: 25, kd: 8, carga: 30, acelMax: 2, antiWindup: false }),
  );
  tela.aoRedimensionar = desenhar;
  desenhar();
}
