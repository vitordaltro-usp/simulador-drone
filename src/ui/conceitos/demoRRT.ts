import { criarRng } from '../../core/rng';
import { PlanejadorRRT, type ConfigRRT, type Retangulo2 } from '../../planning/rrt';
import {
  CORES,
  Tela,
  animarQuandoVisivel,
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

/** RRT × RRT* (src/planning/rrt.ts) crescendo ao vivo, com o custo ao longo do tempo. */
export function demoRRT(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 380);
  const tela = new Tela(canvas);
  const L = 12;
  const A = 7;
  const CENARIOS: Record<string, Retangulo2[]> = {
    paredes: [
      { xMin: 3, yMin: 0, xMax: 3.6, yMax: 5 },
      { xMin: 7, yMin: 2, xMax: 7.6, yMax: 7 },
    ],
    floresta: Array.from({ length: 14 }, (_, k) => {
      const x = 2 + (k % 5) * 1.9 + (Math.floor(k / 5) % 2) * 0.9;
      const y = 1.2 + Math.floor(k / 5) * 2.2;
      return { xMin: x, yMin: y, xMax: x + 0.7, yMax: y + 0.7 };
    }),
    passagem: [
      { xMin: 5.6, yMin: 0, xMax: 6.4, yMax: 3.3 },
      { xMin: 5.6, yMin: 3.7, xMax: 6.4, yMax: 7 },
    ],
  };
  const est = { estrela: true, cenario: 'paredes', velocidade: 10, passo: 0.6, seed: 1 };
  let plan: PlanejadorRRT;
  const hist = { n: [] as number[], custo: [] as number[] };

  const reiniciar = () => {
    const cfg: ConfigRRT = {
      largura: L,
      altura: A,
      obstaculos: CENARIOS[est.cenario] ?? [],
      inicio: { x: 0.8, y: 0.8 },
      destino: { x: 11.2, y: 6.2 },
      passo: est.passo,
      raioDestino: 0.5,
      viesDestino: 0.05,
      estrela: est.estrela,
      gama: 8,
    };
    plan = new PlanejadorRRT(cfg, criarRng(est.seed));
    hist.n.length = 0;
    hist.custo.length = 0;
  };
  reiniciar();

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    const hMapa = tela.altura * 0.72;
    const s = Math.min(tela.largura / L, hMapa / A);
    const ox = (tela.largura - s * L) / 2;
    const P = (x: number, y: number): [number, number] => [ox + x * s, hMapa - y * s];
    ctx.strokeStyle = CORES.grade;
    ctx.strokeRect(ox, 0, L * s, A * s);
    ctx.fillStyle = '#8b5a3c';
    for (const r of plan.cfg.obstaculos) {
      const [x0, y0] = P(r.xMin, r.yMax);
      ctx.fillRect(x0, y0, (r.xMax - r.xMin) * s, (r.yMax - r.yMin) * s);
    }
    ctx.strokeStyle = 'rgba(0,162,199,0.45)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const n of plan.nos) {
      if (n.pai < 0) continue;
      const q = plan.nos[n.pai]!.p;
      ctx.moveTo(...P(n.p.x, n.p.y));
      ctx.lineTo(...P(q.x, q.y));
    }
    ctx.stroke();
    const cam = plan.caminho();
    if (cam.length) {
      ctx.strokeStyle = CORES.amarelo;
      ctx.lineWidth = 3;
      ctx.beginPath();
      cam.forEach((q, i) => (i ? ctx.lineTo(...P(q.x, q.y)) : ctx.moveTo(...P(q.x, q.y))));
      ctx.stroke();
    }
    const marca = (x: number, y: number, cor: string, r: number) => {
      ctx.fillStyle = cor;
      ctx.beginPath();
      ctx.arc(...P(x, y), r, 0, 2 * Math.PI);
      ctx.fill();
    };
    marca(plan.cfg.inicio.x, plan.cfg.inicio.y, CORES.verde, 7);
    ctx.strokeStyle = CORES.vermelho;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(...P(plan.cfg.destino.x, plan.cfg.destino.y), plan.cfg.raioDestino * s, 0, 2 * Math.PI);
    ctx.stroke();
    marca(plan.cfg.destino.x, plan.cfg.destino.y, CORES.vermelho, 4);

    grafico(
      ctx,
      { x: 0, y: hMapa, w: tela.largura, h: tela.altura - hMapa },
      [
        {
          x: hist.n,
          y: hist.custo,
          cor: CORES.amarelo,
          rotulo: t('custo do melhor caminho (m)', 'best path cost (m)'),
        },
      ],
      { xMin: 0, xMax: Math.max(200, plan.amostras), rotuloX: t('amostras', 'samples') },
    );
    const linha = Math.hypot(
      plan.cfg.destino.x - plan.cfg.inicio.x,
      plan.cfg.destino.y - plan.cfg.inicio.y,
    );
    saida.innerHTML = `
      <div><b>${est.estrela ? 'RRT*' : 'RRT'}</b> · ${plan.amostras} ${t('amostras ·', 'samples ·')} ${plan.nos.length} ${t('nós</div>', 'nodes</div>')}
      <div>${t('Primeiro caminho na amostra:', 'First path at sample:')} <b>${plan.primeiroCaminho > 0 ? plan.primeiroCaminho : '…'}</b></div>
      <div>${t('Custo atual:', 'Current cost:')} <b>${Number.isFinite(plan.custoMelhor()) ? fmt(plan.custoMelhor(), 2) + ' m' : '…'}</b> ${t('(linha reta, ignorando paredes:', '(straight line, ignoring walls:')} ${fmt(linha, 2)} m)</div>
      ${est.estrela ? `<div>${t('Raio de vizinhança agora:', 'Neighborhood radius now:')} ${fmt(plan.raio(), 2)} m</div>` : ''}`;
  }

  seletor(
    controles,
    t('Algoritmo', 'Algorithm'),
    [
      ['estrela', 'RRT*'],
      ['simples', 'RRT'],
    ] as const,
    'estrela',
    (v) => {
      est.estrela = v === 'estrela';
      reiniciar();
    },
  );
  seletor(
    controles,
    t('Cenário', 'Scenario'),
    [
      ['paredes', t('Duas paredes', 'Two walls')],
      ['floresta', t('Floresta de pilares', 'Pillar forest')],
      ['passagem', t('Passagem estreita', 'Narrow passage')],
    ] as const,
    'paredes',
    (v) => {
      est.cenario = v;
      reiniciar();
    },
  );
  slider(controles, {
    rotulo: t('Passo de extensão', 'Extension step'),
    min: 0.2,
    max: 2,
    passo: 0.1,
    valor: est.passo,
    formato: (v) => `${fmt(v, 1)} m`,
    aoMudar: (v) => {
      est.passo = v;
      reiniciar();
    },
  });
  slider(controles, {
    rotulo: t('Amostras por quadro', 'Samples per frame'),
    min: 1,
    max: 60,
    passo: 1,
    valor: est.velocidade,
    formato: (v) => v.toFixed(0),
    aoMudar: (v) => (est.velocidade = v),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  let pausado = false;
  const bPausa = botao(botoes, t('⏸ Pausar', '⏸ Pause'), () => {
    pausado = !pausado;
    bPausa.textContent = pausado ? t('▶ Continuar', '▶ Resume') : t('⏸ Pausar', '⏸ Pause');
  });
  botao(botoes, t('Nova seed', 'New seed'), () => {
    est.seed++;
    reiniciar();
  });
  botao(botoes, t('Reiniciar', 'Reset'), reiniciar);
  botaoQuebrar(botoes, t('Passagem estreita', 'Narrow passage'), () => {
    est.cenario = 'passagem';
    controles.querySelectorAll('select')[1]!.value = 'passagem';
    reiniciar();
  });

  animarQuandoVisivel(raiz, () => {
    if (!pausado && plan.amostras < 4000) {
      for (let i = 0; i < est.velocidade; i++) plan.iterar();
      hist.n.push(plan.amostras);
      hist.custo.push(plan.custoMelhor());
    }
    desenhar();
  });
}
