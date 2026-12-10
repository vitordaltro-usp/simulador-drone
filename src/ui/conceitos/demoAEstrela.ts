import { aEstrela, heuristica } from '../../planning/aEstrela';
import { HeapMin } from '../../planning/heapMin';
import { inflar } from '../../planning/inflacao';
import { GradeVoxels, ind3, type Indice3 } from '../../world/gradeVoxels';
import { vec3 } from '../../core/vec3';
import {
  CORES,
  Tela,
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  el,
  fmt,
  montarInterativo,
  seletor,
  slider,
  t,
} from './util';

type Algoritmo = 'octil' | 'zero' | 'gulosa';

/**
 * A* do núcleo numa grade 2D (uma GradeVoxels com nz = 1: os 26 vizinhos
 * viram 8). Desenhe paredes, arraste a largada (verde) e a chegada (vermelha).
 */
export function demoAEstrela(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 380);
  const tela = new Tela(canvas);
  const NX = 36;
  const NY = 20;
  const RES = 0.25;
  const mundo = new GradeVoxels({ nx: NX, ny: NY, nz: 1 }, RES, vec3(0, 0, 0));
  let largada = ind3(3, 10, 0);
  let chegada = ind3(32, 10, 0);
  const est = { alg: 'octil' as Algoritmo, margem: 0.3, velocidade: 6 };

  const paredePadrao = () => {
    mundo.limpar();
    for (let j = 3; j < 17; j++) mundo.definir(18, j, 0, true);
    for (let i = 10; i < 19; i++) mundo.definir(i, 16, 0, true);
    for (let i = 10; i < 19; i++) mundo.definir(i, 3, 0, true);
  };
  paredePadrao();

  let cspace = mundo;
  let ordem: number[] = [];
  let caminho: Indice3[] = [];
  let custo = Infinity;
  let mostrados = 0;
  let motivo = '';

  function gulosa(g: GradeVoxels, a: Indice3, b: Indice3) {
    // Busca gulosa: só olha h (distância estimada até a chegada), ignora o g.
    // NÃO está no núcleo; existe aqui só para comparar com o A*.
    const N = g.total;
    const pai = new Int32Array(N).fill(-1);
    const visto = new Uint8Array(N);
    const h = (c: Indice3) => heuristica('octil', b.i - c.i, b.j - c.j, 0);
    const heap = new HeapMin<{ n: number; f: number }>((x, y) => x.f < y.f);
    const ini = g.indice(a.i, a.j, 0);
    const fim = g.indice(b.i, b.j, 0);
    heap.inserir({ n: ini, f: h(a) });
    visto[ini] = 1;
    const ordemG: number[] = [];
    while (heap.tamanho > 0) {
      const { n } = heap.retirar()!;
      ordemG.push(n);
      if (n === fim) break;
      const c = g.celulaDoIndice(n);
      for (let di = -1; di <= 1; di++)
        for (let dj = -1; dj <= 1; dj++) {
          if (!di && !dj) continue;
          const vi = c.i + di;
          const vj = c.j + dj;
          const livre = (i: number, j: number) => g.dentro(i, j, 0) && !g.ocupado(i, j, 0);
          if (!livre(vi, vj) || !livre(c.i + di, c.j) || !livre(c.i, c.j + dj)) continue;
          const nv = g.indice(vi, vj, 0);
          if (visto[nv]) continue;
          visto[nv] = 1;
          pai[nv] = n;
          heap.inserir({ n: nv, f: h({ i: vi, j: vj, k: 0 }) });
        }
    }
    const cam: Indice3[] = [];
    if (pai[fim] !== -1 || ini === fim)
      for (let n = fim; n !== -1; n = pai[n]!) cam.unshift(g.celulaDoIndice(n));
    let c = 0;
    for (let i = 1; i < cam.length; i++)
      c += Math.hypot(cam[i]!.i - cam[i - 1]!.i, cam[i]!.j - cam[i - 1]!.j);
    return {
      ordem: ordemG,
      caminho: cam,
      custo: cam.length ? c : Infinity,
      motivo: cam.length ? 'ok' : 'sem-caminho',
    };
  }

  function planejar(animar = true) {
    cspace = est.margem > 0 ? inflar(mundo, est.margem, false) : mundo;
    if (est.alg === 'gulosa') {
      const r = gulosa(cspace, largada, chegada);
      ({ ordem, caminho, custo, motivo } = r);
    } else {
      const r = aEstrela(cspace, largada, chegada, {
        heuristica: est.alg,
        registrarExpandidas: true,
      });
      ordem = r.ordemExpansao;
      caminho = r.caminho;
      custo = r.custo;
      motivo = r.motivo;
    }
    mostrados = animar ? 0 : ordem.length;
  }

  // ------------------------------------------------------------- desenho
  const geo = () => {
    const c = Math.min(tela.largura / NX, tela.altura / NY);
    const ox = (tela.largura - c * NX) / 2;
    const oy = (tela.altura - c * NY) / 2;
    return { c, ox, oy };
  };
  const celulaTela = (i: number, j: number): [number, number] => {
    const { c, ox, oy } = geo();
    return [ox + i * c, oy + (NY - 1 - j) * c];
  };
  const celulaDoPixel = (x: number, y: number): Indice3 | null => {
    const { c, ox, oy } = geo();
    const i = Math.floor((x - ox) / c);
    const j = NY - 1 - Math.floor((y - oy) / c);
    return mundo.dentro(i, j, 0) ? ind3(i, j, 0) : null;
  };

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    const { c } = geo();
    const expandidas = new Set(ordem.slice(0, mostrados));
    for (let j = 0; j < NY; j++)
      for (let i = 0; i < NX; i++) {
        const [x, y] = celulaTela(i, j);
        const n = mundo.indice(i, j, 0);
        let cor = '#161b22';
        if (expandidas.has(n)) cor = '#1d3b4a';
        if (cspace !== mundo && cspace.ocupado(i, j, 0)) cor = '#4a3326';
        if (mundo.ocupado(i, j, 0)) cor = '#8b5a3c';
        ctx.fillStyle = cor;
        ctx.fillRect(x + 0.5, y + 0.5, c - 1, c - 1);
      }
    // fronteira: a última célula expandida
    const ultima = ordem[mostrados - 1];
    if (ultima !== undefined && mostrados < ordem.length) {
      const u = mundo.celulaDoIndice(ultima);
      const [x, y] = celulaTela(u.i, u.j);
      ctx.strokeStyle = CORES.claro;
      ctx.lineWidth = 2;
      ctx.strokeRect(x + 1, y + 1, c - 2, c - 2);
    }
    if (mostrados >= ordem.length && caminho.length) {
      ctx.strokeStyle = CORES.amarelo;
      ctx.lineWidth = 3;
      ctx.beginPath();
      caminho.forEach((p, k) => {
        const [x, y] = celulaTela(p.i, p.j);
        if (k === 0) ctx.moveTo(x + c / 2, y + c / 2);
        else ctx.lineTo(x + c / 2, y + c / 2);
      });
      ctx.stroke();
    }
    const marca = (p: Indice3, cor: string) => {
      const [x, y] = celulaTela(p.i, p.j);
      ctx.fillStyle = cor;
      ctx.beginPath();
      ctx.arc(x + c / 2, y + c / 2, c * 0.4, 0, 2 * Math.PI);
      ctx.fill();
    };
    marca(largada, CORES.verde);
    marca(chegada, CORES.vermelho);

    const nomes: Record<Algoritmo, string> = {
      octil: t('A* (heurística octil)', 'A* (octile heuristic)'),
      zero: t('Dijkstra (A* com h = 0)', 'Dijkstra (A* with h = 0)'),
      gulosa: t('Busca gulosa (só h)', 'Greedy search (h only)'),
    };
    const terminou = mostrados >= ordem.length;
    saida.innerHTML = `
      <div><b>${nomes[est.alg]}</b></div>
      <div>${t('Células expandidas:', 'Expanded cells:')} <b>${mostrados}</b>${terminou ? '' : ' …'}</div>
      <div>${t('Custo do caminho:', 'Path cost:')} <b>${terminou ? (motivo === 'ok' ? fmt(custo * RES, 2) + ' m' : t('sem caminho', 'no path')) : '…'}</b></div>
      <div class="nota">${t('Clique e arraste para desenhar/apagar paredes. Arraste os círculos para mover largada e chegada. Cada célula tem', 'Click and drag to draw/erase walls. Drag the circles to move start and goal. Each cell is')} ${RES * 100} cm.</div>`;
  }

  // ----------------------------------------------------------- interação
  let modo: 'nada' | 'largada' | 'chegada' | 'pintar' | 'apagar' = 'nada';
  canvas.addEventListener('pointerdown', (ev) => {
    const [x, y] = tela.ponto(ev);
    const cel = celulaDoPixel(x, y);
    if (!cel) return;
    canvas.setPointerCapture(ev.pointerId);
    if (cel.i === largada.i && cel.j === largada.j) modo = 'largada';
    else if (cel.i === chegada.i && cel.j === chegada.j) modo = 'chegada';
    else {
      modo = mundo.ocupado(cel.i, cel.j, 0) ? 'apagar' : 'pintar';
      mundo.definir(cel.i, cel.j, 0, modo === 'pintar');
    }
    planejar(false);
  });
  canvas.addEventListener('pointermove', (ev) => {
    if (modo === 'nada') return;
    const [x, y] = tela.ponto(ev);
    const cel = celulaDoPixel(x, y);
    if (!cel) return;
    if (modo === 'largada' && !mundo.ocupado(cel.i, cel.j, 0)) largada = cel;
    else if (modo === 'chegada' && !mundo.ocupado(cel.i, cel.j, 0)) chegada = cel;
    else if (modo === 'pintar' || modo === 'apagar') {
      const bloqueia =
        (cel.i === largada.i && cel.j === largada.j) ||
        (cel.i === chegada.i && cel.j === chegada.j);
      if (!bloqueia) mundo.definir(cel.i, cel.j, 0, modo === 'pintar');
    }
    planejar(false);
  });
  canvas.addEventListener('pointerup', () => {
    if (modo !== 'nada') planejar(true);
    modo = 'nada';
  });

  const selAlg = seletor(
    controles,
    t('Algoritmo', 'Algorithm'),
    [
      ['octil', t('A* (octil)', 'A* (octile)')],
      ['zero', t('Dijkstra (h = 0)', 'Dijkstra (h = 0)')],
      ['gulosa', t('Busca gulosa (só h)', 'Greedy search (h only)')],
    ] as const,
    est.alg,
    (v) => {
      est.alg = v;
      planejar();
    },
  );
  const sMargem = slider(controles, {
    rotulo: t('Margem (inflação)', 'Margin (inflation)'),
    min: 0,
    max: 0.75,
    passo: 0.05,
    valor: est.margem,
    formato: (v) => `${fmt(v, 2)} m`,
    aoMudar: (v) => {
      est.margem = v;
      planejar(false);
    },
  });
  slider(controles, {
    rotulo: t('Velocidade da animação', 'Animation speed'),
    min: 1,
    max: 40,
    passo: 1,
    valor: est.velocidade,
    formato: (v) => `${v.toFixed(0)} ${t('células/quadro', 'cells/frame')}`,
    aoMudar: (v) => (est.velocidade = v),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('▶ Rodar de novo', '▶ Run again'), () => planejar(true));
  botao(botoes, t('Passo a passo', 'Step by step'), () => {
    if (mostrados >= ordem.length) mostrados = 0;
    passoAPasso = true;
    mostrados++;
  });
  botao(botoes, t('Labirinto padrão', 'Default maze'), () => {
    paredePadrao();
    planejar();
  });
  botao(botoes, t('Limpar paredes', 'Clear walls'), () => {
    mundo.limpar();
    planejar();
  });
  botaoQuebrar(botoes, t('Busca gulosa no beco', 'Greedy search in the dead end'), () => {
    paredePadrao();
    largada = ind3(3, 10, 0);
    chegada = ind3(32, 10, 0);
    selAlg.value = 'gulosa';
    est.alg = 'gulosa';
    planejar();
  });
  botaoQuebrar(botoes, t('Margem zero', 'Zero margin'), () => {
    sMargem.valor = 0;
    planejar();
  });

  let passoAPasso = false;
  canvas.addEventListener('pointerdown', () => (passoAPasso = false));
  animarQuandoVisivel(raiz, () => {
    if (!passoAPasso && mostrados < ordem.length)
      mostrados = Math.min(ordem.length, mostrados + est.velocidade);
    desenhar();
  });
  planejar();
}
