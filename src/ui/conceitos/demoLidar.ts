import { IDENTIDADE } from '../../core/quat';
import { vec3, type Vec3 } from '../../core/vec3';
import { LIDAR_PADRAO, Lidar, pontoDoFeixe, type Varredura } from '../../perception/lidar';
import { MapaOcupacao } from '../../perception/mapaOcupacao';
import { GradeVoxels } from '../../world/gradeVoxels';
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
  t,
  EN,
} from './util';

/**
 * LIDAR (src/perception/lidar.ts) e mapa de ocupação com log-odds
 * (src/perception/mapaOcupacao.ts), numa fatia horizontal do mundo: um LIDAR
 * de 1 canal girando no plano. À esquerda o mundo verdadeiro, à direita o
 * que o drone sabe.
 */
export function demoLidar(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 360);
  const tela = new Tela(canvas);
  const NX = 28;
  const NY = 18;
  const RES = 0.5;
  const Z = 0.75; // altura do voo: camada k = 1
  const mundo = new GradeVoxels({ nx: NX, ny: NY, nz: 3 }, RES, vec3(0, 0, 0));
  const parede = (i0: number, i1: number, j0: number, j1: number) => {
    for (let k = 0; k < 3; k++)
      for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) mundo.definir(i, j, k, true);
  };
  parede(0, NX - 1, 0, 0);
  parede(0, NX - 1, NY - 1, NY - 1);
  parede(0, 0, 0, NY - 1);
  parede(NX - 1, NX - 1, 0, NY - 1);
  parede(9, 9, 0, 10);
  parede(18, 18, 7, NY - 1);
  parede(12, 15, 4, 5);
  for (const [i, j] of [
    [4, 13],
    [6, 15],
    [23, 4],
    [22, 10],
    [24, 13],
  ] as const)
    parede(i, i, j, j);

  const est = { feixes: 90, ruido: 0.02, alcance: 6 };
  let lidar = new Lidar({
    ...LIDAR_PADRAO,
    canais: 1,
    elevacaoMin: 0,
    elevacaoMax: 0,
    feixesHorizontais: est.feixes,
  });
  let mapa = new MapaOcupacao(mundo);
  let pos: Vec3 = vec3(2.5, 2.5, Z);
  let alvo: Vec3 = pos;
  let ultima: Varredura | null = null;
  let tempo = 0;
  let proxVarredura = 0;
  let celulaMouse: number | null = null;

  const configurar = () => {
    lidar = new Lidar(
      {
        ...LIDAR_PADRAO,
        canais: 1,
        elevacaoMin: 0,
        elevacaoMax: 0,
        feixesHorizontais: est.feixes,
        ruido: est.ruido,
        alcance: est.alcance,
      },
      1,
    );
  };

  const livre = (p: Vec3) => {
    const c = mundo.celulaDe(p);
    return !mundo.ocupado(c.i, c.j, 1);
  };

  const geo = () => {
    const meia = tela.largura / 2 - 6;
    const c = Math.min(meia / NX, tela.altura / NY);
    return { c, oy: (tela.altura - c * NY) / 2, ox: [0, tela.largura / 2 + 6] as const };
  };
  const P = (p: Vec3, painel: 0 | 1): [number, number] => {
    const { c, oy, ox } = geo();
    return [ox[painel] + (p.x / RES) * c, oy + (NY - p.y / RES) * c];
  };

  function desenhar() {
    const ctx = tela.ctx;
    tela.limpar();
    const { c } = geo();
    for (const painel of [0, 1] as const) {
      for (let j = 0; j < NY; j++)
        for (let i = 0; i < NX; i++) {
          const n = mundo.indice(i, j, 1);
          const [x, y] = P(vec3(i * RES, (j + 1) * RES, 0), painel);
          let cor: string;
          if (painel === 0) cor = mundo.celulas[n] ? '#8b5a3c' : '#161b22';
          else {
            // cinza = não sei (p = 0,5); escuro = livre; claro = ocupado
            const p = mapa.probabilidade(n);
            const v = Math.round(20 + 215 * p);
            cor = `rgb(${v},${v},${Math.round(v * 0.95 + 8)})`;
          }
          ctx.fillStyle = cor;
          ctx.fillRect(x, y, c - 0.5, c - 0.5);
        }
    }
    // feixes no painel do mundo
    if (ultima) {
      ctx.lineWidth = 1;
      for (let f = 0; f < ultima.direcoes_W.length; f++) {
        const fim = pontoDoFeixe(ultima, f);
        ctx.strokeStyle =
          ultima.tipos[f] === 'nada' ? 'rgba(0,162,199,0.18)' : 'rgba(0,162,199,0.5)';
        ctx.beginPath();
        ctx.moveTo(...P(ultima.origem_W, 0));
        ctx.lineTo(...P(fim, 0));
        ctx.stroke();
        if (ultima.tipos[f] !== 'nada') {
          for (const painel of [0, 1] as const) {
            ctx.fillStyle = CORES.amarelo;
            const [x, y] = P(fim, painel);
            ctx.fillRect(x - 1.5, y - 1.5, 3, 3);
          }
        }
      }
    }
    for (const painel of [0, 1] as const) {
      ctx.fillStyle = CORES.verde;
      ctx.beginPath();
      ctx.arc(...P(pos, painel), 6, 0, 2 * Math.PI);
      ctx.fill();
    }
    ctx.fillStyle = CORES.texto;
    ctx.font = '12px system-ui, sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(
      t('mundo verdadeiro (o drone não vê isto)', 'true world (the drone does not see this)'),
      P(vec3(0.1, NY * RES, 0), 0)[0],
      12,
    );
    ctx.fillText(
      t('mapa de ocupação (o que o drone sabe)', 'occupancy map (what the drone knows)'),
      P(vec3(0.1, NY * RES, 0), 1)[0],
      12,
    );

    let info = '';
    if (celulaMouse !== null) {
      const L = mapa.L[celulaMouse]!;
      info = `<div>${t('Célula sob o mouse', 'Cell under the mouse')}: L = ${fmt(L, 2)}, p(${t('ocupada', 'occupied')}) = ${fmt(mapa.probabilidade(celulaMouse), 2)} → <b>${EN ? { ocupada: 'occupied', livre: 'free', desconhecida: 'unknown' }[mapa.estado(celulaMouse)] : mapa.estado(celulaMouse)}</b></div>`;
    }
    const conhecidas = [...Array(NX * NY).keys()].filter(
      (k) => mapa.estado(mundo.indice(k % NX, Math.floor(k / NX), 1)) !== 'desconhecida',
    ).length;
    saida.innerHTML = `
      <div>${t('Varreduras:', 'Scans:')} ${mapa.varreduras} ${t('· feixes por varredura:', '· beams per scan:')} ${lidar.feixes}</div>
      <div>${t('Células conhecidas nesta camada:', 'Known cells in this layer:')} ${conhecidas} ${t('de', 'of')} ${NX * NY}</div>
      ${info}
      <div class="nota">${t('Clique em qualquer painel para mandar o drone para lá. Passe o mouse no mapa para ver o log-odds de uma célula.', 'Click on either panel to send the drone there. Hover over the map to see the log-odds of a cell.')}</div>`;
  }

  const paraMundo = (ev: PointerEvent): { p: Vec3; painel: 0 | 1 } => {
    const [x, y] = tela.ponto(ev);
    const { c, oy, ox } = geo();
    const painel: 0 | 1 = x >= ox[1] ? 1 : 0;
    return { p: vec3(((x - ox[painel]) / c) * RES, (NY - (y - oy) / c) * RES, Z), painel };
  };
  canvas.addEventListener('pointerdown', (ev) => {
    const { p } = paraMundo(ev);
    if (mundo.dentro(Math.floor(p.x / RES), Math.floor(p.y / RES), 1)) alvo = p;
  });
  canvas.addEventListener('pointermove', (ev) => {
    const { p, painel } = paraMundo(ev);
    const i = Math.floor(p.x / RES);
    const j = Math.floor(p.y / RES);
    celulaMouse = painel === 1 && mundo.dentro(i, j, 1) ? mundo.indice(i, j, 1) : null;
  });
  canvas.addEventListener('pointerleave', () => (celulaMouse = null));

  const s = {
    feixes: slider(controles, {
      rotulo: t('Feixes por volta', 'Beams per revolution'),
      min: 4,
      max: 360,
      passo: 2,
      valor: est.feixes,
      formato: (v) => v.toFixed(0),
      aoMudar: (v) => ((est.feixes = v), configurar()),
    }),
    ruido: slider(controles, {
      rotulo: t('Ruído da distância (σ)', 'Range noise (σ)'),
      min: 0,
      max: 0.3,
      passo: 0.01,
      valor: est.ruido,
      formato: (v) => `${fmt(v * 100, 0)} cm`,
      aoMudar: (v) => ((est.ruido = v), configurar()),
    }),
    alcance: slider(controles, {
      rotulo: t('Alcance', 'Range'),
      min: 1,
      max: 12,
      passo: 0.5,
      valor: est.alcance,
      formato: (v) => `${fmt(v, 1)} m`,
      aoMudar: (v) => ((est.alcance = v), configurar()),
    }),
  };
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Apagar mapa', 'Clear map'), () => {
    mapa = new MapaOcupacao(mundo);
  });
  botao(botoes, t('Padrão do projeto', 'Project default'), () => {
    s.feixes.valor = 90;
    s.ruido.valor = 0.02;
    s.alcance.valor = 6;
  });
  botaoQuebrar(botoes, t('Poucos feixes', 'Too few beams'), () => {
    mapa = new MapaOcupacao(mundo);
    s.feixes.valor = 10;
  });
  botaoQuebrar(botoes, t('Sensor ruim', 'Bad sensor'), () => {
    mapa = new MapaOcupacao(mundo);
    s.ruido.valor = 0.25;
  });

  animarQuandoVisivel(raiz, (dt) => {
    tempo += dt;
    // anda até o alvo a 1,5 m/s, sem entrar em parede
    const d = vec3(alvo.x - pos.x, alvo.y - pos.y, 0);
    const dist = Math.hypot(d.x, d.y);
    if (dist > 0.02) {
      const k = Math.min(1, (1.5 * dt) / dist);
      const novo = vec3(pos.x + d.x * k, pos.y + d.y * k, Z);
      if (livre(novo)) pos = novo;
      else alvo = pos;
    }
    if (tempo >= proxVarredura) {
      proxVarredura = tempo + 0.1; // 10 Hz, como o LIDAR do projeto
      ultima = lidar.varrer(pos, IDENTIDADE, mundo, tempo);
      mapa.integrar(ultima);
    }
    desenhar();
  });
}
