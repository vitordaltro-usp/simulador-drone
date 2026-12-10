import { criarRng } from '../../core/rng';
import { MAPA_OCUPACAO_PADRAO } from '../../perception/mapaOcupacao';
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
 * Uma célula só do mapa de ocupação, ao longo de 80 varreduras. Nas
 * primeiras 40 há uma porta fechada (ocupada); depois ela abre (livre).
 * O sensor erra de vez em quando. Os pesos e limites são os do projeto
 * (MAPA_OCUPACAO_PADRAO).
 */
export function demoLogOdds(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 300);
  const tela = new Tela(canvas);
  const c = MAPA_OCUPACAO_PADRAO;
  const N = 80;
  const est = { acerto: 0.85, limitar: true, seed: 3 };

  function desenhar() {
    const rng = criarRng(est.seed);
    const k: number[] = [];
    const Ls: number[] = [];
    const ps: number[] = [];
    const ingenuo: number[] = [];
    let L = 0;
    let ultimaMedida: number;
    let virouLivre = NaN;
    for (let n = 1; n <= N; n++) {
      const verdade = n <= N / 2; // porta fechada até a metade
      const certo = rng() < est.acerto;
      const mediuOcupada = certo ? verdade : !verdade;
      L += mediuOcupada ? c.lOcupado : c.lLivre;
      if (est.limitar) L = Math.max(c.lMin, Math.min(c.lMax, L));
      ultimaMedida = mediuOcupada ? 1 : 0;
      if (!verdade && Number.isNaN(virouLivre) && L < c.limiarLivre) virouLivre = n - N / 2;
      k.push(n);
      Ls.push(L);
      ps.push(1 / (1 + Math.exp(-L)));
      ingenuo.push(ultimaMedida);
    }
    tela.limpar();
    const h = tela.altura;
    grafico(
      tela.ctx,
      { x: 0, y: 0, w: tela.largura, h: h * 0.55 },
      [{ x: k, y: Ls, cor: CORES.amarelo, rotulo: 'log-odds L' }],
      {
        xMin: 0,
        xMax: N,
        rotuloY: 'L = ln(p / (1 − p))',
        linhasY: [
          { y: c.limiarOcupado, cor: CORES.vermelho },
          { y: c.limiarLivre, cor: CORES.verde },
          ...(est.limitar
            ? [
                { y: c.lMax, cor: '#5b6470' },
                { y: c.lMin, cor: '#5b6470' },
              ]
            : []),
        ],
      },
    );
    grafico(
      tela.ctx,
      { x: 0, y: h * 0.55, w: tela.largura, h: h * 0.45 },
      [
        {
          x: k,
          y: ingenuo,
          cor: CORES.roxo,
          rotulo: t('só a última medida', 'last measurement only'),
          tracejada: true,
        },
        { x: k, y: ps, cor: CORES.azul, rotulo: t('p(ocupada)', 'p(occupied)') },
      ],
      {
        xMin: 0,
        xMax: N,
        yMin: -0.05,
        yMax: 1.05,
        rotuloX: t('varredura (a porta abre na 40ª)', 'scan (the door opens at the 40th)'),
      },
    );
    saida.innerHTML = `
      <div>${t('Cada medida "ocupada" soma', 'Each "occupied" measurement adds')} <b>${fmt(c.lOcupado, 2)}</b>; ${t('cada "livre" soma', 'each "free" one adds')} <b>${fmt(c.lLivre, 2)}</b>.</div>
      <div>${t('L preso em', 'L clamped to')} [${fmt(c.lMin, 1)}, ${fmt(c.lMax, 1)}]: ${est.limitar ? t('sim', 'yes') : `<b class="aviso">${t('não', 'no')}</b>`}</div>
      <div>${t('Depois que a porta abriu, o mapa levou', 'After the door opened, the map took')} <b>${Number.isNaN(virouLivre) ? t('mais de 40', 'more than 40') : virouLivre}</b> ${t('varreduras para marcar a célula como livre.', 'scans to mark the cell as free.')}</div>
      <div class="nota">${t('Linhas vermelha e verde: a partir delas a célula conta como ocupada ou livre. Entre elas, "não sei".', 'Red and green lines: beyond them the cell counts as occupied or free. Between them, "don\'t know".')}</div>`;
  }

  slider(controles, {
    rotulo: t('Acerto do sensor', 'Sensor accuracy'),
    min: 0.55,
    max: 1,
    passo: 0.01,
    valor: est.acerto,
    formato: (v) => `${fmt(v * 100, 0)} %`,
    aoMudar: (v) => ((est.acerto = v), desenhar()),
  });
  const cLim = caixaMarcar(
    controles,
    t('Limitar L (lMin, lMax)', 'Clamp L (lMin, lMax)'),
    est.limitar,
    (v) => {
      est.limitar = v;
      desenhar();
    },
  );
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Outros erros (nova seed)', 'Other errors (new seed)'), () => {
    est.seed++;
    desenhar();
  });
  botaoQuebrar(botoes, t('Mapa teimoso (sem limite)', 'Stubborn map (no clamp)'), () => {
    cLim.checked = false;
    est.limitar = false;
    desenhar();
  });
  tela.aoRedimensionar = desenhar;
  desenhar();
}
