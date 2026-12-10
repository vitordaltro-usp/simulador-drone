import { passoEulerSemiImplicito, passoRK4, type Derivada } from '../../physics/integradores';
import {
  CORES,
  type Serie,
  Tela,
  botaoQuebrar,
  caixaMarcar,
  fmt,
  grafico,
  montarInterativo,
  slider,
  t,
} from './util';

/**
 * Euler × RK4 numa mola (oscilador harmônico), onde a resposta exata é
 * conhecida: x(t) = cos(ωt). Os integradores são os do núcleo; o Euler
 * explícito "comum" é escrito aqui só para comparar (o simulador não usa).
 */
export function demoIntegradores(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 340);
  const tela = new Tela(canvas);
  const W = 2 * Math.PI; // 1 oscilação por segundo
  const f: Derivada = (x) => [x[1] ?? 0, -W * W * (x[0] ?? 0)];
  const T = 6;
  const est = { dt: 0.05, explicito: true, semi: true, rk4: true };

  function passoEulerExplicito(x: readonly number[], g: Derivada, dt: number): number[] {
    const d = g(x);
    return x.map((v, i) => v + (d[i] ?? 0) * dt);
  }

  function simular(passo: (x: readonly number[], g: Derivada, dt: number) => number[]) {
    const t: number[] = [0];
    const pos: number[] = [1];
    const energia: number[] = [1];
    let x = [1, 0];
    const n = Math.ceil(T / est.dt);
    for (let i = 1; i <= n; i++) {
      x = passo(x, f, est.dt);
      t.push(i * est.dt);
      pos.push(x[0]!);
      energia.push(x[0]! ** 2 + (x[1]! / W) ** 2);
    }
    return { t, pos, energia };
  }

  function desenhar() {
    tela.limpar();
    const exatoT: number[] = [];
    const exatoX: number[] = [];
    for (let i = 0; i <= 600; i++) {
      exatoT.push((i / 600) * T);
      exatoX.push(Math.cos(W * (i / 600) * T));
    }
    const ex = simular(passoEulerExplicito);
    const se = simular(passoEulerSemiImplicito);
    const rk = simular(passoRK4);
    const series: Serie[] = [
      { x: exatoT, y: exatoX, cor: CORES.claro, rotulo: t('exato', 'exact'), tracejada: true },
    ];
    const seriesE: Serie[] = [];
    if (est.explicito) {
      series.push({
        x: ex.t,
        y: ex.pos,
        cor: CORES.vermelho,
        rotulo: t('Euler explícito', 'Explicit Euler'),
        tracejada: false,
      });
      seriesE.push({ x: ex.t, y: ex.energia, cor: CORES.vermelho });
    }
    if (est.semi) {
      series.push({
        x: se.t,
        y: se.pos,
        cor: CORES.amarelo,
        rotulo: t('Euler semi-implícito', 'Semi-implicit Euler'),
        tracejada: false,
      });
      seriesE.push({ x: se.t, y: se.energia, cor: CORES.amarelo });
    }
    if (est.rk4) {
      series.push({ x: rk.t, y: rk.pos, cor: CORES.azul, rotulo: 'RK4', tracejada: false });
      seriesE.push({ x: rk.t, y: rk.energia, cor: CORES.azul });
    }
    const h = tela.altura;
    grafico(tela.ctx, { x: 0, y: 0, w: tela.largura, h: h * 0.62 }, series, {
      xMin: 0,
      xMax: T,
      yMin: -2,
      yMax: 2,
      rotuloY: t('posição x (m)', 'position x (m)'),
    });
    grafico(tela.ctx, { x: 0, y: h * 0.62, w: tela.largura, h: h * 0.38 }, seriesE, {
      xMin: 0,
      xMax: T,
      yMin: 0,
      yMax: 3,
      rotuloX: 't (s)',
      rotuloY: t('energia (1 = correta)', 'energy (1 = correct)'),
      linhasY: [{ y: 1, cor: CORES.texto }],
    });
    const erro = (s: { pos: number[]; t: number[] }) =>
      Math.abs(s.pos[s.pos.length - 1]! - Math.cos(W * s.t[s.t.length - 1]!));
    saida.innerHTML = `
      <div>${t('Passos por oscilação:', 'Steps per oscillation:')} ${fmt(1 / est.dt, 0)}</div>
      <div>${t('Erro no fim', 'Final error')} (|x − x<sub>${t('exato', 'exact')}</sub>|):</div>
      <div><span style="color:${CORES.vermelho}">${t('Euler explícito', 'Explicit Euler')}</span> ${fmt(erro(ex), 4)}</div>
      <div><span style="color:${CORES.amarelo}">${t('Euler semi-implícito', 'Semi-implicit Euler')}</span> ${fmt(erro(se), 4)}</div>
      <div><span style="color:${CORES.azul}">RK4</span> ${fmt(erro(rk), 6)}</div>`;
  }

  slider(controles, {
    rotulo: t('Passo dt', 'Step dt'),
    min: 0.002,
    max: 0.2,
    passo: 0.002,
    valor: est.dt,
    formato: (v) => `${fmt(v * 1000, 0)} ms`,
    aoMudar: (v) => {
      est.dt = v;
      desenhar();
    },
  }).input.id = 'dt-integradores';
  caixaMarcar(
    controles,
    t('Euler explícito', 'Explicit Euler'),
    est.explicito,
    (v) => ((est.explicito = v), desenhar()),
  );
  caixaMarcar(
    controles,
    t('Euler semi-implícito', 'Semi-implicit Euler'),
    est.semi,
    (v) => ((est.semi = v), desenhar()),
  );
  caixaMarcar(controles, 'RK4', est.rk4, (v) => ((est.rk4 = v), desenhar()));
  const s = controles.querySelector<HTMLInputElement>('#dt-integradores')!;
  botaoQuebrar(controles, t('Passo grande demais', 'Step too large'), () => {
    s.value = '0.16';
    s.dispatchEvent(new Event('input'));
  });
  tela.aoRedimensionar = desenhar;
  desenhar();
}
