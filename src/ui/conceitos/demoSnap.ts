import { norma, vec3, type Vec3 } from '../../core/vec3';
import {
  LIMITES_TRAJETORIA_PADRAO,
  escalarTempo,
  trajetoriaNosLimites,
} from '../../planning/limitesTrajetoria';
import type { OrdemTrajetoria } from '../../planning/trajetoria';
import {
  CORES,
  Tela,
  botao,
  botaoQuebrar,
  el,
  fmt,
  grafico,
  montarInterativo,
  seletor,
  slider,
  t,
} from './util';

/**
 * Minimum snap / minimum jerk do núcleo (src/planning/trajetoria.ts) passando
 * por waypoints que você arrasta. Embaixo, velocidade e aceleração no tempo.
 */
export function demoSnap(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 420);
  const tela = new Tela(canvas);
  const L = 10;
  const A = 5;
  const V_MAX = 3;
  const A_MAX = 5;
  let pontos: Vec3[] = [vec3(1, 1, 0), vec3(3.5, 4, 0), vec3(6, 1.2, 0), vec3(9, 3.8, 0)];
  const est = { ordem: 4 as OrdemTrajetoria | 0, fator: 1 };

  const hMapa = () => tela.altura * 0.55;
  const geo = () => {
    const s = Math.min(tela.largura / L, hMapa() / A);
    return { s, ox: (tela.largura - s * L) / 2 };
  };
  const P = (p: Vec3): [number, number] => {
    const { s, ox } = geo();
    return [ox + p.x * s, hMapa() - p.y * s];
  };

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    const { s, ox } = geo();
    ctx.strokeStyle = CORES.grade;
    for (let x = 0; x <= L; x++) {
      ctx.beginPath();
      ctx.moveTo(ox + x * s, 0);
      ctx.lineTo(ox + x * s, A * s);
      ctx.stroke();
    }
    for (let y = 0; y <= A; y++) {
      ctx.beginPath();
      ctx.moveTo(ox, hMapa() - y * s);
      ctx.lineTo(ox + L * s, hMapa() - y * s);
      ctx.stroke();
    }
    // linhas retas (o caminho do A*)
    ctx.strokeStyle = '#5b6470';
    ctx.setLineDash([5, 4]);
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    pontos.forEach((p, i) => (i ? ctx.lineTo(...P(p)) : ctx.moveTo(...P(p))));
    ctx.stroke();
    ctx.setLineDash([]);

    const ts: number[] = [];
    const v: number[] = [];
    const a: number[] = [];
    let custo = NaN;
    let duracao: number;
    if (est.ordem) {
      // Tempos ajustados aos limites como no simulador (ADR-018); a escala vem por cima.
      const traj = escalarTempo(
        trajetoriaNosLimites(pontos, LIMITES_TRAJETORIA_PADRAO, { ordem: est.ordem }),
        est.fator,
      );
      duracao = traj.duracao;
      custo = traj.custo();
      ctx.strokeStyle = CORES.azul;
      ctx.lineWidth = 3;
      ctx.beginPath();
      for (let k = 0; k <= 400; k++) {
        const tk = (k / 400) * traj.duracao;
        const am = traj.amostrar(tk);
        if (k) ctx.lineTo(...P(am.pos_W));
        else ctx.moveTo(...P(am.pos_W));
        ts.push(tk);
        v.push(norma(am.vel_W));
        a.push(norma(am.acel_W));
      }
      ctx.stroke();
    } else {
      // Linha reta com perfil trapezoidal, parando em cada waypoint: o "seguir parando" da Fase 3.
      // Perfil trapezoidal (acelera, cruza, freia) com a escala de tempo aplicada:
      // tempo × f  ⇒  velocidade ÷ f e aceleração ÷ f².
      const f = est.fator;
      let t0 = 0;
      for (let i = 1; i < pontos.length; i++) {
        const d = Math.hypot(pontos[i]!.x - pontos[i - 1]!.x, pontos[i]!.y - pontos[i - 1]!.y);
        const longo = d >= (V_MAX * V_MAX) / A_MAX;
        const T = longo ? d / V_MAX + V_MAX / A_MAX : 2 * Math.sqrt(d / A_MAX);
        const ta = longo ? V_MAX / A_MAX : T / 2;
        for (let k = 0; k <= 50; k++) {
          const tk = (k / 50) * T;
          const vel = tk < ta ? A_MAX * tk : tk > T - ta ? A_MAX * (T - tk) : V_MAX;
          ts.push(t0 + tk * f);
          v.push(vel / f);
          a.push((tk < ta || tk > T - ta ? A_MAX : 0) / (f * f));
        }
        t0 += T * f;
      }
      duracao = t0;
    }
    for (const [i, p] of pontos.entries()) {
      ctx.fillStyle =
        i === 0 ? CORES.verde : i === pontos.length - 1 ? CORES.vermelho : CORES.amarelo;
      ctx.beginPath();
      ctx.arc(...P(p), 8, 0, 2 * Math.PI);
      ctx.fill();
    }
    const resto = tela.altura - hMapa();
    grafico(
      ctx,
      { x: 0, y: hMapa(), w: tela.largura / 2, h: resto },
      [{ x: ts, y: v, cor: CORES.azul, rotulo: '|v|' }],
      {
        xMin: 0,
        xMax: duracao,
        yMin: 0,
        rotuloX: 't (s)',
        rotuloY: t('velocidade (m/s)', 'speed (m/s)'),
        linhasY: [{ y: V_MAX, cor: CORES.vermelho }],
      },
    );
    grafico(
      ctx,
      { x: tela.largura / 2, y: hMapa(), w: tela.largura / 2, h: resto },
      [{ x: ts, y: a, cor: CORES.amarelo, rotulo: '|a|' }],
      {
        xMin: 0,
        xMax: duracao,
        yMin: 0,
        rotuloX: 't (s)',
        rotuloY: t('aceleração (m/s²)', 'acceleration (m/s²)'),
        linhasY: [{ y: A_MAX, cor: CORES.vermelho }],
      },
    );
    const vPico = Math.max(...v);
    const aPico = Math.max(...a);
    const nomes = {
      0: t('Retas, parando em cada ponto', 'Straight lines, stopping at each point'),
      3: t('Minimum jerk (grau 5)', 'Minimum jerk (degree 5)'),
      4: t('Minimum snap (grau 7)', 'Minimum snap (degree 7)'),
    };
    saida.innerHTML = `
      <div><b>${nomes[est.ordem]}</b> ${t('· duração', '· duration')} ${fmt(duracao, 2)} s</div>
      <div>${t('Pico de velocidade:', 'Peak speed:')} <b class="${vPico > V_MAX * 1.001 ? 'aviso' : ''}">${fmt(vPico, 2)} m/s</b> (${t('limite', 'limit')} ${V_MAX})</div>
      <div>${t('Pico de aceleração:', 'Peak acceleration:')} <b class="${aPico > A_MAX * 1.001 ? 'aviso' : ''}">${fmt(aPico, 2)} m/s²</b> (${t('limite', 'limit')} ${A_MAX})</div>
      ${Number.isFinite(custo) ? `<div>${t('Custo', 'Cost')} (∫ |${est.ordem === 4 ? t('derivada 4ª', '4th derivative') : t('derivada 3ª', '3rd derivative')}|² dt): ${t(custo.toExponential(2).replace('.', ','), custo.toExponential(2))}</div>` : t('<div>Nas quinas a velocidade vai a zero: é preciso parar para virar.</div>', '<div>At the corners the speed goes to zero: it has to stop to turn.</div>')}
      <div class="nota">${t('Arraste os pontos. Clique duplo num espaço vazio adiciona um ponto; clique duplo num ponto o remove.', 'Drag the points. Double-click an empty spot to add a point; double-click a point to remove it.')}</div>`;
  }

  let arrastando = -1;
  const maisPerto = (x: number, y: number) => {
    let melhor = -1;
    let d = 14;
    pontos.forEach((p, i) => {
      const [px, py] = P(p);
      const di = Math.hypot(px - x, py - y);
      if (di < d) {
        d = di;
        melhor = i;
      }
    });
    return melhor;
  };
  const paraMundo = (x: number, y: number) => {
    const { s, ox } = geo();
    return vec3(
      Math.max(0.2, Math.min(L - 0.2, (x - ox) / s)),
      Math.max(0.2, Math.min(A - 0.2, (hMapa() - y) / s)),
      0,
    );
  };
  canvas.addEventListener('pointerdown', (ev) => {
    const [x, y] = tela.ponto(ev);
    arrastando = maisPerto(x, y);
    if (arrastando >= 0) canvas.setPointerCapture(ev.pointerId);
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (arrastando < 0) return;
    const [x, y] = tela.ponto(ev);
    const novo = paraMundo(x, y);
    const viz = [pontos[arrastando - 1], pontos[arrastando + 1]];
    if (viz.some((q) => q && Math.hypot(q.x - novo.x, q.y - novo.y) < 0.15)) return;
    pontos[arrastando] = novo;
    desenhar();
  });
  canvas.addEventListener('pointerup', () => (arrastando = -1));
  canvas.addEventListener('dblclick', (ev) => {
    const [x, y] = tela.ponto(ev);
    if (y > hMapa()) return;
    const i = maisPerto(x, y);
    if (i >= 0) {
      if (pontos.length > 2) pontos.splice(i, 1);
    } else {
      // insere no trecho mais próximo
      const novo = paraMundo(x, y);
      let melhor = pontos.length - 1;
      let d = Infinity;
      for (let k = 1; k < pontos.length; k++) {
        const m = vec3(
          (pontos[k - 1]!.x + pontos[k]!.x) / 2,
          (pontos[k - 1]!.y + pontos[k]!.y) / 2,
          0,
        );
        const dk = Math.hypot(m.x - novo.x, m.y - novo.y);
        if (dk < d) {
          d = dk;
          melhor = k;
        }
      }
      pontos.splice(melhor, 0, novo);
    }
    desenhar();
  });

  const sel = seletor(
    controles,
    t('Trajetória', 'Trajectory'),
    [
      ['4', t('Minimum snap (projeto)', 'Minimum snap (project)')],
      ['3', 'Minimum jerk'],
      ['0', t('Retas parando nos pontos', 'Straight lines, stopping at points')],
    ] as const,
    '4',
    (v) => {
      est.ordem = Number(v) as 0 | 3 | 4;
      desenhar();
    },
  );
  const sFator = slider(controles, {
    rotulo: t('Escala do tempo', 'Time scale'),
    min: 0.3,
    max: 2,
    passo: 0.05,
    valor: est.fator,
    formato: (v) => `× ${fmt(v, 2)}`,
    aoMudar: (v) => {
      est.fator = v;
      desenhar();
    },
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Pontos iniciais', 'Initial points'), () => {
    pontos = [vec3(1, 1, 0), vec3(3.5, 4, 0), vec3(6, 1.2, 0), vec3(9, 3.8, 0)];
    sFator.valor = 1;
  });
  botaoQuebrar(botoes, t('Pouco tempo', 'Too little time'), () => {
    sel.value = '4';
    est.ordem = 4;
    sFator.valor = 0.45;
  });
  botaoQuebrar(botoes, t('Zigue-zague apertado', 'Tight zigzag'), () => {
    pontos = [
      vec3(1, 1, 0),
      vec3(2.2, 4, 0),
      vec3(3.4, 1, 0),
      vec3(4.6, 4, 0),
      vec3(5.8, 1, 0),
      vec3(9, 2.5, 0),
    ];
    desenhar();
  });
  tela.aoRedimensionar = desenhar;
  desenhar();
}
