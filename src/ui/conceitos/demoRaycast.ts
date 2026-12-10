import { normalizar, sub, vec3, type Vec3 } from '../../core/vec3';
import { percorrerRaio } from '../../world/raycast';
import { GradeVoxels } from '../../world/gradeVoxels';
import {
  CORES,
  Tela,
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  caixaMarcar,
  el,
  fmt,
  montarInterativo,
  slider,
  t,
} from './util';

/**
 * Percurso de raio de face em face (src/world/raycast.ts, Amanatides & Woo)
 * contra o jeito ingênuo, que anda em passos fixos e testa o ponto.
 */
export function demoRaycast(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 360);
  const tela = new Tela(canvas);
  const NX = 24;
  const NY = 14;
  const RES = 0.5;
  const grade = new GradeVoxels({ nx: NX, ny: NY, nz: 1 }, RES, vec3(0, 0, 0));
  const blocos: [number, number][] = [
    [12, 9],
    [13, 8],
    [6, 3],
    [6, 4],
    [7, 4],
    [18, 2],
    [18, 3],
    [18, 4],
    [19, 4],
  ];
  for (let j = 0; j < NY; j++) {
    grade.definir(0, j, 0, true);
    grade.definir(NX - 1, j, 0, true);
  }
  for (let i = 0; i < NX; i++) {
    grade.definir(i, 0, 0, true);
    grade.definir(i, NY - 1, 0, true);
  }
  for (const [i, j] of blocos) grade.definir(i, j, 0, true);

  let origem = vec3(2.3, 2.1, 0.25);
  let alvo = vec3(9.6, 5.9, 0.25);
  const est = { passo: 0.4, ingenuo: true };

  const geo = () => {
    const c = Math.min(tela.largura / NX, tela.altura / NY);
    return { c, ox: (tela.largura - c * NX) / 2, oy: (tela.altura - c * NY) / 2 };
  };
  const P = (p: Vec3): [number, number] => {
    const { c, ox, oy } = geo();
    return [ox + (p.x / RES) * c, oy + (NY - p.y / RES) * c];
  };
  const M = (x: number, y: number): Vec3 => {
    const { c, ox, oy } = geo();
    return vec3(((x - ox) / c) * RES, (NY - (y - oy) / c) * RES, 0.25);
  };

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    const { c } = geo();
    const d = sub(alvo, origem);
    const comp = Math.hypot(d.x, d.y);
    const dir = normalizar(vec3(d.x, d.y, 0));

    // Amanatides & Woo: cada célula tocada, em ordem, até a primeira parede.
    const visitadas: number[] = [];
    let tBateu = Infinity;
    percorrerRaio(grade, origem, dir, comp, (n, tEntrada) => {
      visitadas.push(n);
      if (grade.celulas[n] === 1) {
        tBateu = tEntrada;
        return false;
      }
      return true;
    });

    // Ingênuo: um ponto a cada `passo` metros.
    const amostradas = new Set<number>();
    let tIngenuo = Infinity;
    for (let t = 0; t <= comp; t += est.passo) {
      const cel = grade.celulaDe(vec3(origem.x + dir.x * t, origem.y + dir.y * t, 0.25));
      if (!grade.dentro(cel.i, cel.j, 0)) break;
      const n = grade.indice(cel.i, cel.j, 0);
      amostradas.add(n);
      if (grade.celulas[n] === 1) {
        tIngenuo = t;
        break;
      }
    }

    for (let j = 0; j < NY; j++)
      for (let i = 0; i < NX; i++) {
        const n = grade.indice(i, j, 0);
        const [x, y] = P(vec3(i * RES, (j + 1) * RES, 0));
        let cor = grade.celulas[n] === 1 ? '#8b5a3c' : '#161b22';
        if (visitadas.includes(n)) cor = grade.celulas[n] === 1 ? CORES.vermelho : '#1d3b4a';
        ctx.fillStyle = cor;
        ctx.fillRect(x + 0.5, y + 0.5, c - 1, c - 1);
      }
    // ordem de visita
    ctx.fillStyle = CORES.claro;
    ctx.font = `${Math.max(9, c * 0.3)}px system-ui, sans-serif`;
    ctx.textAlign = 'center';
    visitadas.forEach((n, k) => {
      const cel = grade.celulaDoIndice(n);
      const [x, y] = P(vec3((cel.i + 0.5) * RES, (cel.j + 0.5) * RES, 0));
      ctx.fillText(String(k + 1), x, y + 4);
    });

    // raio
    ctx.strokeStyle = CORES.amarelo;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(...P(origem));
    ctx.lineTo(...P(alvo));
    ctx.stroke();
    if (est.ingenuo) {
      ctx.fillStyle = CORES.roxo;
      for (let t = 0; t <= Math.min(comp, tIngenuo); t += est.passo) {
        const [x, y] = P(vec3(origem.x + dir.x * t, origem.y + dir.y * t, 0));
        ctx.beginPath();
        ctx.arc(x, y, 3.5, 0, 2 * Math.PI);
        ctx.fill();
      }
    }
    for (const [p, cor] of [
      [origem, CORES.verde],
      [alvo, CORES.azul],
    ] as const) {
      ctx.fillStyle = cor;
      ctx.beginPath();
      ctx.arc(...P(p), 7, 0, 2 * Math.PI);
      ctx.fill();
    }
    const faltou = Number.isFinite(tBateu) && !(tIngenuo <= tBateu + est.passo);
    saida.innerHTML = `
      <div>${t('Face em face', 'Face to face')}: <b>${visitadas.length}</b> ${t('células visitadas', 'cells visited')}, ${Number.isFinite(tBateu) ? `${t('bateu a', 'hit at')} <b>${fmt(tBateu, 2)} m</b>` : t('caminho livre', 'clear path')}</div>
      ${est.ingenuo ? `<div>${t('Passo fixo de', 'Fixed step of')} ${fmt(est.passo, 2)} m: ${Number.isFinite(tIngenuo) ? `${t('bateu a', 'hit at')} ${fmt(tIngenuo, 2)} m` : t('não bateu em nada', 'hit nothing')}${faltou ? ` <b class="aviso">${t('(atravessou a parede!)', '(went through the wall!)')}</b>` : ''}</div>` : ''}
      <div class="nota">${t('Arraste o ponto verde (origem) e o azul (fim do raio). Os números mostram a ordem em que as células são visitadas.', 'Drag the green point (origin) and the blue one (end of the ray). The numbers show the order in which cells are visited.')}</div>`;
  }

  let arrastando: 'origem' | 'alvo' | null = null;
  canvas.addEventListener('pointerdown', (ev) => {
    const [x, y] = tela.ponto(ev);
    const dO = Math.hypot(...(P(origem).map((v, i) => v - [x, y][i]!) as [number, number]));
    const dA = Math.hypot(...(P(alvo).map((v, i) => v - [x, y][i]!) as [number, number]));
    arrastando = dO < dA ? 'origem' : 'alvo';
    canvas.setPointerCapture(ev.pointerId);
    mover(ev);
  });
  const mover = (ev: PointerEvent) => {
    if (!arrastando) return;
    const [x, y] = tela.ponto(ev);
    const p = M(x, y);
    const q = vec3(
      Math.max(0.05, Math.min(NX * RES - 0.05, p.x)),
      Math.max(0.05, Math.min(NY * RES - 0.05, p.y)),
      0.25,
    );
    if (arrastando === 'origem') origem = q;
    else alvo = q;
  };
  canvas.addEventListener('pointermove', mover);
  canvas.addEventListener('pointerup', () => (arrastando = null));

  caixaMarcar(
    controles,
    t('Comparar com passo fixo', 'Compare with fixed step'),
    est.ingenuo,
    (v) => (est.ingenuo = v),
  );
  const sPasso = slider(controles, {
    rotulo: t('Passo fixo', 'Fixed step'),
    min: 0.05,
    max: 1,
    passo: 0.05,
    valor: est.passo,
    formato: (v) => `${fmt(v, 2)} m`,
    aoMudar: (v) => (est.passo = v),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Posição inicial', 'Initial position'), () => {
    origem = vec3(2.3, 2.1, 0.25);
    alvo = vec3(9.6, 5.9, 0.25);
  });
  botaoQuebrar(botoes, t('Raspar na quina', 'Graze the corner'), () => {
    // Raspa a quina do bloco (12, 9): o raio passa só ~7 cm dentro dele.
    origem = vec3(4.2, 2.25, 0.25);
    alvo = vec3(8.9, 6.95, 0.25);
    sPasso.valor = 0.5;
  });
  tela.aoRedimensionar = desenhar;
  animarQuandoVisivel(raiz, desenhar);
}
