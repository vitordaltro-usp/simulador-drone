import { criarRng } from '../../core/rng';
import { vec3, type Vec3 } from '../../core/vec3';
import { Rastreador, preverPosicao } from '../../perception/rastreador';
import {
  CORES,
  Tela,
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  el,
  fmt,
  montarInterativo,
  slider,
} from './util';

/**
 * Filtro α-β do rastreador da Fase 5 (src/perception/rastreador.ts): um
 * pássaro voa em curvas, o sensor mede a posição com ruído a 20 Hz, e o
 * filtro estima posição e velocidade para prever onde ele estará.
 */
export function demoRastreador(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 340);
  const tela = new Tela(canvas);
  const est = { alfa: 0.7, beta: 0.4, ruido: 0.05, horizonte: 0.5 };
  const rastreador = new Rastreador({ alfa: est.alfa, beta: est.beta, tempoMemoria: 1 });
  const rng = criarRng(5);
  const gauss = () =>
    Math.sqrt(-2 * Math.log(Math.max(rng(), 1e-12))) * Math.cos(2 * Math.PI * rng());
  const verdade = (t: number): Vec3 => vec3(3.2 * Math.sin(0.45 * t), 1.8 * Math.sin(0.9 * t), 0);

  let t = 0;
  let proxLeitura = 0;
  const medidas: Vec3[] = [];
  const estimativas: Vec3[] = [];
  const previsoes: { alvo: number; p: Vec3 }[] = [];
  let erroMedio = 0;
  let nErros = 0;

  const reiniciar = () => {
    rastreador.config.alfa = est.alfa;
    rastreador.config.beta = est.beta;
    rastreador.limpar();
    medidas.length = 0;
    estimativas.length = 0;
    previsoes.length = 0;
    erroMedio = 0;
    nErros = 0;
  };

  const P = (p: Vec3): [number, number] => {
    const s = Math.min(tela.largura / 8, tela.altura / 5);
    return [tela.largura / 2 + p.x * s, tela.altura / 2 - p.y * s];
  };

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    // trilha verdadeira
    ctx.strokeStyle = '#2a313a';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let k = 0; k <= 400; k++) {
      const q = verdade((k / 400) * 14);
      if (k) ctx.lineTo(...P(q));
      else ctx.moveTo(...P(q));
    }
    ctx.stroke();
    ctx.fillStyle = 'rgba(142,78,198,0.7)';
    for (const m of medidas.slice(-30)) {
      const [x, y] = P(m);
      ctx.fillRect(x - 2, y - 2, 4, 4);
    }
    ctx.strokeStyle = CORES.azul;
    ctx.lineWidth = 2;
    ctx.beginPath();
    estimativas.slice(-60).forEach((e, k) => (k ? ctx.lineTo(...P(e)) : ctx.moveTo(...P(e))));
    ctx.stroke();
    const o = rastreador.lista[0];
    if (o) {
      const agora = preverPosicao(o, t);
      const futuro = preverPosicao(o, t + est.horizonte);
      ctx.strokeStyle = CORES.amarelo;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.moveTo(...P(agora));
      ctx.lineTo(...P(futuro));
      ctx.stroke();
      ctx.setLineDash([]);
      ctx.beginPath();
      ctx.arc(...P(futuro), 6, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.strokeStyle = CORES.verde;
      ctx.beginPath();
      ctx.arc(...P(verdade(t + est.horizonte)), 6, 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.fillStyle = CORES.claro;
    ctx.beginPath();
    ctx.arc(...P(verdade(t)), 5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.font = '12px system-ui, sans-serif';
    ctx.textAlign = 'left';
    const leg: [string, string][] = [
      [CORES.claro, 'pássaro (verdade)'],
      [CORES.roxo, 'medidas com ruído'],
      [CORES.azul, 'estimativa do filtro'],
      [CORES.amarelo, `previsão daqui a ${fmt(est.horizonte, 1)} s`],
      [CORES.verde, `onde ele estará de fato`],
    ];
    leg.forEach(([cor, txt], k) => {
      ctx.fillStyle = cor;
      ctx.fillText(txt, 10, 16 + k * 15);
    });
    saida.innerHTML = `
      <div>Velocidade estimada: ${o ? fmt(Math.hypot(o.vel_W.x, o.vel_W.y), 2) : '…'} m/s</div>
      <div>Erro médio da previsão a ${fmt(est.horizonte, 1)} s: <b>${nErros ? fmt(erroMedio * 100, 0) + ' cm' : '…'}</b></div>
      <div class="nota">O erro só conta depois que o tempo da previsão passa e dá para comparar com a verdade.</div>`;
  }

  const sAlfa = slider(controles, {
    rotulo: 'α (quanto confia na medida)',
    min: 0.05,
    max: 1,
    passo: 0.05,
    valor: est.alfa,
    formato: (v) => fmt(v, 2),
    aoMudar: (v) => ((est.alfa = v), reiniciar()),
  });
  const sBeta = slider(controles, {
    rotulo: 'β (quão rápido corrige a velocidade)',
    min: 0,
    max: 1,
    passo: 0.02,
    valor: est.beta,
    formato: (v) => fmt(v, 2),
    aoMudar: (v) => ((est.beta = v), reiniciar()),
  });
  const sRuido = slider(controles, {
    rotulo: 'Ruído do sensor (σ)',
    min: 0,
    max: 0.3,
    passo: 0.01,
    valor: est.ruido,
    formato: (v) => `${fmt(v * 100, 0)} cm`,
    aoMudar: (v) => ((est.ruido = v), reiniciar()),
  });
  slider(controles, {
    rotulo: 'Horizonte da previsão',
    min: 0.1,
    max: 1.5,
    passo: 0.1,
    valor: est.horizonte,
    formato: (v) => `${fmt(v, 1)} s`,
    aoMudar: (v) => ((est.horizonte = v), reiniciar()),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, 'Padrão do projeto', () => {
    sAlfa.valor = 0.7;
    sBeta.valor = 0.4;
    sRuido.valor = 0.05;
  });
  botaoQuebrar(botoes, 'Só a última medida', () => {
    sAlfa.valor = 1;
    sBeta.valor = 1;
    sRuido.valor = 0.1;
  });
  botaoQuebrar(botoes, 'Velocidade preguiçosa', () => {
    sAlfa.valor = 0.3;
    sBeta.valor = 0.02;
  });

  animarQuandoVisivel(raiz, (dt) => {
    t += dt;
    while (t >= proxLeitura) {
      const v = verdade(proxLeitura);
      const m = vec3(v.x + est.ruido * gauss(), v.y + est.ruido * gauss(), 0);
      rastreador.atualizar([{ id: 1, tipo: 'passaro', pos_W: m, tempo: proxLeitura }], proxLeitura);
      medidas.push(m);
      const o = rastreador.lista[0];
      if (o) {
        estimativas.push(o.pos_W);
        previsoes.push({
          alvo: proxLeitura + est.horizonte,
          p: preverPosicao(o, proxLeitura + est.horizonte),
        });
      }
      proxLeitura += 0.05; // 20 Hz
    }
    while (previsoes.length && previsoes[0]!.alvo <= t) {
      const pr = previsoes.shift()!;
      const v = verdade(pr.alvo);
      const e = Math.hypot(pr.p.x - v.x, pr.p.y - v.y);
      nErros++;
      erroMedio += (e - erroMedio) / Math.min(nErros, 200);
    }
    if (medidas.length > 400) medidas.splice(0, 200);
    if (estimativas.length > 400) estimativas.splice(0, 200);
    desenhar();
  });
}
