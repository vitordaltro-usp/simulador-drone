import GUI from 'lil-gui';
import { distancia, norma } from '../core/vec3';
import { preverPosicao } from '../perception/rastreador';
import { AgentesVisual, type AgenteDesenho } from '../render/agentes3d';
import { Cena3D, type NomeCamera } from '../render/cena3d';
import { TrajetoriaVisual } from '../render/trajetoria3d';
import { VoxelsVisual } from '../render/voxels3d';
import {
  EpisodioDinamico,
  distanciaAoAgenteMaisProximo,
  type ResultadoEpisodio,
} from '../sim/episodioDinamico';
import type { EventoNavegador } from '../sim/navegadorDinamico';
import { Acumulador } from '../sim/relogio';
import { FREQ_FISICA_3D } from '../sim/simulador3d';
import { Telemetria } from '../sim/telemetria';
import type { ResultadoTrajetoria } from '../planning/trajetoriaSegura';
import { DIFICULDADES, FORMAS, type NomeDificuldade } from '../world/agentes';
import { CENARIOS_PRONTOS, cenarioDeJSON, cenarioLabirinto, type Cenario } from '../world/cenario';
import { focoEmCampoDeTexto } from './entrada';
import { GraficoTelemetria } from './graficos';
import '../estilo.css';

// Fase 5: obstáculos dinâmicos. Esta camada só liga as peças: agentes em
// src/world, sensor e rastreador em src/perception, marcação/conflito/CPA em
// src/planning, navegador e episódio em src/sim.

const AMOSTRAS_POR_S = 50;
const DIVISOR_TELEMETRIA = FREQ_FISICA_3D / AMOSTRAS_POR_S;
const CANAIS = ['t', 'dObst', 'folga', 'vel', 'velRef'] as const;

const areaCena = document.querySelector<HTMLElement>('#area-cena');
const areaGraficos = document.querySelector<HTMLElement>('#graficos');
const info = document.querySelector<HTMLElement>('#info');
const status = document.querySelector<HTMLElement>('#status');
const diario = document.querySelector<HTMLElement>('#diario');
if (!areaCena || !areaGraficos) throw new Error('Elementos da página não encontrados');

const cena = new Cena3D(areaCena);
const voxels = new VoxelsVisual();
const desenhoTrajetoria = new TrajetoriaVisual();
const desenhoAgentes = new AgentesVisual();
cena.mundoENU.add(voxels.raiz, desenhoTrajetoria.raiz, desenhoAgentes.raiz);
const telemetria = new Telemetria(CANAIS, 30 * AMOSTRAS_POR_S);

const CAMERAS: Record<string, NomeCamera> = { Livre: 'livre', Seguir: 'seguir', FPV: 'fpv' };
const NIVEIS: Record<string, NomeDificuldade> = {
  'Fácil (2 pássaros, 1 pessoa)': 'facil',
  'Médio (4 pássaros, 2 pessoas)': 'medio',
  'Difícil (7 pássaros, 4 pessoas)': 'dificil',
};

const ui = {
  pronto: 'Labirinto',
  nivel: 'medio' as NomeDificuldade,
  seed: 1,
  camera: 'livre' as NomeCamera,
  velocidade: 1,
  pausado: false,
  escalaVisual: 3,
  reativo: true,
  periodico: true,
  alcance: 5,
  ruido: 0,
  horizonte: 1,
  mostrarPrevisoes: true,
  mostrarMarcadas: true,
  mostrarAlcance: true,
  mostrarCspace: false,
  nBenchmark: 20,
};

let cenario: Cenario = cenarioLabirinto();
let ep: EpisodioDinamico | null = null;
let voando = false;
let eventosMostrados = 0;
let trajetoriaDesenhada: ResultadoTrajetoria | null = null;

function mostrarStatus(texto: string, tipo: 'ok' | 'erro' | '' = ''): void {
  if (!status) return;
  status.textContent = texto;
  status.className = tipo;
}

const TEXTO_RESULTADO: Record<ResultadoEpisodio, string> = {
  voando: 'voando',
  chegou: 'chegou',
  'bateu-agente': 'bateu num obstáculo móvel',
  'bateu-parede': 'bateu numa parede',
  'sem-caminho': 'sem caminho',
  'tempo-esgotado': 'tempo esgotado (ficou esperando demais)',
};

// ------------------------------------------------------------------ ações

function novoEpisodio(seed = ui.seed): EpisodioDinamico {
  return new EpisodioDinamico(clonarCenario(cenario), {
    dificuldade: DIFICULDADES[ui.nivel],
    seed,
    sensor: { alcance: ui.alcance, ruido: ui.ruido, frequencia: 20 },
    navegador: {
      reativo: ui.reativo,
      intervaloPeriodico: ui.periodico ? 1.5 : 0,
      marcacao: { horizonte: ui.horizonte, dt: 0.1, folga: 0.1 },
    },
  });
}

/** O episódio não pode mexer no cenário da página (cópia rasa com mundo clonado). */
function clonarCenario(c: Cenario): Cenario {
  return { ...c, mundo: c.mundo.clonar() };
}

function limparDesenho(): void {
  telemetria.limpar();
  cena.limparRastro();
  desenhoTrajetoria.limpar();
  desenhoAgentes.limpar();
  voxels.definirCaminho([], []);
  voxels.definirCspace(null, null);
  trajetoriaDesenhada = null;
  eventosMostrados = 0;
  if (diario) diario.textContent = '';
}

function voar(): void {
  limparDesenho();
  ep = novoEpisodio();
  acumulador.reiniciar();
  voando = !ep.terminou;
  mostrarStatus(
    voando
      ? `Voando (seed ${ui.seed}). S = gerar surpresa.`
      : `Não deu para começar: ${ep.navegador.eventos.at(-1)?.texto ?? ''}`,
    voando ? 'ok' : 'erro',
  );
}

function parar(): void {
  voando = false;
  ep = null;
  limparDesenho();
  mostrarStatus('Parado. Clique em "Voar" (V).');
}

function surpresa(): void {
  if (!ep || !voando) {
    mostrarStatus('A surpresa só vale com o drone voando (V).', 'erro');
    return;
  }
  const a = ep.surpresa();
  mostrarStatus(
    a
      ? `Surpresa! Um pássaro (${FORMAS.passaro.raio * 2 * 100} cm de envergadura) vem a ${norma(a.vel_W).toFixed(1)} m/s cruzar o caminho do drone.`
      : 'Não achei lugar livre para a surpresa agora.',
    a ? 'ok' : 'erro',
  );
}

function carregarCenario(c: Cenario): void {
  cenario = c;
  voxels.definirMundo(c.mundo);
  voxels.definirPontos(c.mundo, c.largada, c.chegada);
  parar();
  const { min, max } = c.mundo.limites;
  const [cx, cy] = [(min.x + max.x) / 2, (min.y + max.y) / 2];
  const tam = Math.max(max.x - min.x, max.y - min.y);
  cena.orbita.target.set(cx, 0, -cy + tam * 0.08);
  cena.cameraLivre.position.set(cx, tam * 1.4, -cy + tam * 0.5);
  cena.orbita.update();
  mostrarStatus(`Cenário "${c.nome}" carregado. Clique em "Voar" (V).`);
}

const seletorArquivo = document.createElement('input');
seletorArquivo.type = 'file';
seletorArquivo.accept = '.json,application/json';
seletorArquivo.addEventListener('change', async () => {
  const arq = seletorArquivo.files?.[0];
  seletorArquivo.value = '';
  if (!arq) return;
  try {
    carregarCenario(cenarioDeJSON(JSON.parse(await arq.text())));
  } catch (e) {
    mostrarStatus(`Não deu para abrir "${arq.name}": ${(e as Error).message}`, 'erro');
  }
});

function mudarCamera(nome: NomeCamera): void {
  ui.camera = nome;
  cena.camera = nome;
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

// ------------------------------------------------------------- benchmark
// Roda N episódios (seeds 1…N) sem desenhar, um pedaço por quadro para a
// página não travar. Mostra quantos chegaram e as seeds que falharam (para
// rever cada falha com "Voar" e a seed).

let benchmark: {
  seed: number;
  ep: EpisodioDinamico;
  contagem: Record<string, number>;
  falhas: string[];
  inicio: number;
} | null = null;

function rodarBenchmark(): void {
  parar();
  benchmark = { seed: 1, ep: novoEpisodio(1), contagem: {}, falhas: [], inicio: performance.now() };
}

function passoBenchmark(): void {
  const b = benchmark;
  if (!b) return;
  const limite = performance.now() + 30; // ~30 ms de CPU por quadro
  while (performance.now() < limite) {
    b.ep.avancar(500);
    if (!b.ep.terminou) continue;
    const r = b.ep.resultado;
    b.contagem[r] = (b.contagem[r] ?? 0) + 1;
    if (r !== 'chegou')
      b.falhas.push(`seed ${b.seed}: ${TEXTO_RESULTADO[r]} em ${b.ep.tempo.toFixed(1)} s`);
    if (b.seed >= ui.nBenchmark) {
      const ok = b.contagem['chegou'] ?? 0;
      mostrarStatus(
        `Benchmark (${cenario.nome}, ${ui.nivel}): chegou em ${ok} de ${ui.nBenchmark} ` +
          `(${((100 * ok) / ui.nBenchmark).toFixed(0)}%) em ${((performance.now() - b.inicio) / 1000).toFixed(0)} s. ` +
          (b.falhas.length
            ? `Falhas: ${b.falhas.join(' · ')}. Para rever, ponha a seed e clique em Voar.`
            : ''),
        ok === ui.nBenchmark ? 'ok' : '',
      );
      benchmark = null;
      return;
    }
    b.seed++;
    b.ep = novoEpisodio(b.seed);
  }
  mostrarStatus(`Benchmark: episódio ${b.seed} de ${ui.nBenchmark}…`);
}

// ------------------------------------------------------------------ painel
const gui = new GUI({
  title: 'Fase 5: obstáculos dinâmicos',
  container: document.querySelector('#gui')!,
});

const pastaVoo = gui.addFolder('Voo');
pastaVoo.add({ voar }, 'voar').name('▶ Voar (V)');
pastaVoo.add({ surpresa }, 'surpresa').name('⚡ Gerar surpresa (S)');
pastaVoo.add({ parar }, 'parar').name('Parar (R)');
pastaVoo.add(ui, 'camera', CAMERAS).name('câmera (C)').onChange(mudarCamera).listen();
pastaVoo.add(ui, 'velocidade', [0.25, 0.5, 1, 2, 4]).name('velocidade');
pastaVoo.add(ui, 'pausado').name('pausar (espaço)').listen();
pastaVoo
  .add(ui, 'escalaVisual', 1, 8, 0.5)
  .name('drone desenhado N× maior')
  .onChange((v: number) => (cena.escalaVisual = v));

const pastaObst = gui.addFolder('Obstáculos');
pastaObst.add(ui, 'nivel', NIVEIS).name('dificuldade');
pastaObst.add(ui, 'seed', 1, 9999, 1).name('seed').listen();
pastaObst
  .add({ nova: () => ((ui.seed = 1 + Math.floor(Math.random() * 9999)), voar()) }, 'nova')
  .name('Seed nova e voar (N)');
pastaObst
  .add(ui, 'pronto', Object.keys(CENARIOS_PRONTOS))
  .name('cenário')
  .onChange((nome: string) => carregarCenario((CENARIOS_PRONTOS[nome] ?? cenarioLabirinto)()));
pastaObst.add({ abrir: () => seletorArquivo.click() }, 'abrir').name('Abrir cenário JSON…');

const pastaDesvio = gui.addFolder('Desvio (D8) e sensor');
pastaDesvio.add(ui, 'reativo').name('camada reativa (CPA)');
pastaDesvio.add(ui, 'periodico').name('replanejar também a cada 1,5 s');
pastaDesvio.add(ui, 'horizonte', 0.5, 2, 0.1).name('horizonte da previsão (s)');
pastaDesvio.add(ui, 'alcance', 1, 10, 0.5).name('alcance do sensor (m)');
pastaDesvio.add(ui, 'ruido', 0, 0.2, 0.01).name('ruído do sensor (m)');
pastaDesvio.add(ui, 'mostrarPrevisoes').name('mostrar previsões');
pastaDesvio
  .add(ui, 'mostrarMarcadas')
  .name('mostrar rastro marcado')
  .onChange((v: boolean) => desenhoAgentes.mostrarMarcadas(v));
pastaDesvio.add(ui, 'mostrarAlcance').name('mostrar alcance do sensor');
pastaDesvio
  .add(ui, 'mostrarCspace')
  .name('mostrar margem (C-space)')
  .onChange((v: boolean) => voxels.mostrar({ cspace: v }));

const pastaBench = gui.addFolder('Benchmark');
pastaBench.close();
pastaBench.add(ui, 'nBenchmark', [10, 20, 50, 100]).name('episódios');
pastaBench.add({ rodarBenchmark }, 'rodarBenchmark').name('Rodar (seeds 1…N)');
pastaBench
  .add({ cancelar: () => ((benchmark = null), mostrarStatus('Benchmark cancelado.')) }, 'cancelar')
  .name('Cancelar');

document.querySelector('#gui')!.addEventListener('change', (ev) => {
  const alvo = ev.target;
  if (alvo instanceof HTMLSelectElement || alvo instanceof HTMLInputElement) {
    if (!focoEmCampoDeTexto(alvo)) alvo.blur();
  }
});
const ORDEM_CAMERAS: NomeCamera[] = ['livre', 'seguir', 'fpv'];
window.addEventListener('keydown', (ev) => {
  if (focoEmCampoDeTexto(ev.target)) return;
  if (ev.code === 'KeyV') voar();
  else if (ev.code === 'KeyS') surpresa();
  else if (ev.code === 'KeyR') parar();
  else if (ev.code === 'KeyN') {
    ui.seed = 1 + Math.floor(Math.random() * 9999);
    voar();
  } else if (ev.code === 'Space') {
    ui.pausado = !ui.pausado;
    ev.preventDefault();
  } else if (ev.code === 'KeyC') {
    const i = ORDEM_CAMERAS.indexOf(ui.camera);
    mudarCamera(ORDEM_CAMERAS[(i + 1) % ORDEM_CAMERAS.length] ?? 'livre');
  }
});

// ------------------------------------------------------------------ gráficos
const graficos: { g: GraficoTelemetria; canais: readonly (typeof CANAIS)[number][] }[] = [
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Distância ao obstáculo móvel mais próximo',
        unidade: 'm',
        series: [
          { rotulo: 'distância', cor: '#ff8a3d' },
          { rotulo: 'raio do drone (bate)', cor: '#e5484d', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['dObst', 'folga'],
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Velocidade',
        unidade: 'm/s',
        series: [
          { rotulo: '|v|', cor: '#00a2c7' },
          { rotulo: '|v| ref', cor: '#00a2c7', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['vel', 'velRef'],
  },
];

function atualizarGraficos(): void {
  const t = telemetria.serie('t');
  for (const { g, canais } of graficos) g.atualizar([t, ...canais.map((c) => telemetria.serie(c))]);
}

function redimensionar(): void {
  cena.redimensionar();
  for (const { g } of graficos) g.redimensionar(areaGraficos!.clientWidth - 16);
}
window.addEventListener('resize', redimensionar);
redimensionar();

// ------------------------------------------------------------------ desenho

function desenharTrajetoria(r: ResultadoTrajetoria): void {
  const tr = r.trajetoria;
  const pontos = [];
  const vel = [];
  for (let t = 0; t <= tr.duracao; t += 0.02) {
    pontos.push(tr.derivada(t, 0));
    const v = tr.derivada(t, 1);
    vel.push(Math.hypot(v.x, v.y, v.z));
  }
  desenhoTrajetoria.definir(pontos, vel, 3, []);
}

function desenharEpisodio(e: EpisodioDinamico): void {
  const nav = e.navegador;
  const vistos = new Set(e.deteccoes.map((d) => d.id));
  const ameacas = new Set(nav.ameacas.map((a) => a.id));
  if (nav.ultimoConflito) ameacas.add(nav.ultimoConflito.id);
  const lista: AgenteDesenho[] = e.agentes.lista.map((a) => ({
    id: a.id,
    tipo: a.tipo,
    pos_W: a.pos_W,
    vel_W: a.vel_W,
    raio: FORMAS[a.tipo].raio,
    alturaTotal: FORMAS[a.tipo].alturaTotal,
    visto: vistos.has(a.id),
    ameaca: ameacas.has(a.id),
  }));
  desenhoAgentes.definirAgentes(lista);
  desenhoAgentes.definirPrevisoes(
    ui.mostrarPrevisoes
      ? e.rastreador.lista.map((o) => ({
          pos_W: preverPosicao(o, e.tempo),
          previsto_W: preverPosicao(o, e.tempo + ui.horizonte),
          dz: o.tipo === 'pessoa' ? FORMAS.pessoa.alturaTotal / 2 : 0,
        }))
      : [],
  );
  desenhoAgentes.definirAlcance(e.sim.estado.pos_W, ui.alcance, ui.mostrarAlcance);

  // Trajetória e rastro marcado mudam só quando há plano novo.
  if (nav.trajetoriaAtual && nav.trajetoriaAtual !== trajetoriaDesenhada) {
    trajetoriaDesenhada = nav.trajetoriaAtual;
    desenharTrajetoria(trajetoriaDesenhada);
    const t = nav.ultimaTentativa;
    if (t) {
      desenhoAgentes.definirMarcadas(
        t.marcadas.map((n) => t.crenca.centro(t.crenca.celulaDoIndice(n))),
        t.crenca.resolucao,
      );
      desenhoAgentes.mostrarMarcadas(ui.mostrarMarcadas);
      if (t.plano) {
        voxels.definirCaminho([], t.plano.waypoints_W);
        voxels.definirCspace(t.crenca, t.plano.cspace);
        voxels.mostrar({ cspace: ui.mostrarCspace });
      }
    }
  }

  // Diário de eventos do navegador.
  const ev = nav.eventos;
  if (diario && ev.length !== eventosMostrados) {
    eventosMostrados = ev.length;
    diario.textContent = ev
      .slice(-6)
      .map((x: EventoNavegador) => `${x.tempo.toFixed(1)} s · ${x.texto}`)
      .join('\n');
  }
}

// ------------------------------------------------------------------ laço
const acumulador = new Acumulador(1 / FREQ_FISICA_3D);
let anterior = performance.now();
let quadro = 0;

function quadroAnimacao(agora: number): void {
  const decorrido = Math.min((agora - anterior) / 1000, 0.1);
  anterior = agora;
  passoBenchmark();

  const e = ep;
  if (e && voando && !ui.pausado) {
    const n = acumulador.passos(decorrido * ui.velocidade);
    for (let i = 0; i < n && !e.terminou; i++) {
      e.passo();
      if (e.sim.passos % DIVISOR_TELEMETRIA === 0) {
        const s = e.sim.estado;
        const vr = e.sim.referenciaAtual.vel_W;
        telemetria.registrar({
          t: e.tempo,
          dObst: Math.min(5, distanciaAoAgenteMaisProximo(s.pos_W, e.agentes.lista)),
          folga: e.sim.raioColisao,
          vel: Math.hypot(s.vel_W.x, s.vel_W.y, s.vel_W.z),
          velRef: vr ? Math.hypot(vr.x, vr.y, vr.z) : 0,
        });
      }
    }
    if (e.terminou) {
      voando = false;
      const nav = e.navegador;
      const col = e.sim.colisao;
      const agente = e.agentes.lista.find((a) => a.id === col?.agente);
      mostrarStatus(
        `${TEXTO_RESULTADO[e.resultado]} em ${e.tempo.toFixed(1)} s` +
          (agente ? ` (${agente.tipo === 'passaro' ? 'pássaro' : 'pessoa'} ${agente.id})` : '') +
          ` · ${nav.replanejamentos} replanejamentos · camada reativa ativa em ` +
          `${((100 * nav.ciclosReativos) / Math.max(1, e.tempo * 20)).toFixed(0)}% do tempo · ` +
          `menor distância a um obstáculo móvel: ${(100 * e.folgaMinima).toFixed(0)} cm.`,
        e.resultado === 'chegou' ? 'ok' : 'erro',
      );
    }
  }
  if (e) desenharEpisodio(e);

  const s = e?.sim.estado;
  if (s && e) {
    cena.desenhar(
      s.pos_W,
      s.q_WB,
      voando ? e.sim.referenciaAtual.pos_W : null,
      s.motores,
      voando && !ui.pausado ? decorrido : 0,
      voando && quadro % 2 === 0,
    );
  } else {
    const c = cenario.mundo.centro(cenario.largada);
    cena.desenhar(
      { x: c.x, y: c.y, z: 0 },
      { w: 1, x: 0, y: 0, z: 0 },
      null,
      [0, 0, 0, 0],
      0,
      false,
    );
  }
  if (quadro++ % 3 === 0) atualizarGraficos();

  if (info) {
    const nav = e?.navegador;
    info.textContent = e
      ? `${voando ? 'VOANDO' : 'FIM'} · t = ${e.tempo.toFixed(1)} s · estado: ${nav!.estado} · ` +
        `|v| = ${Math.hypot(e.sim.estado.vel_W.x, e.sim.estado.vel_W.y, e.sim.estado.vel_W.z).toFixed(2)} m/s · ` +
        `vendo ${e.deteccoes.length}, rastreando ${e.rastreador.trilhas.size} de ${e.agentes.lista.length} · ` +
        `${nav!.replanejamentos} replanejamentos · desvio reativo ${(100 * distancia(nav!.desvio_W, { x: 0, y: 0, z: 0 })).toFixed(0)} cm` +
        (ui.pausado ? ' · PAUSADO' : '')
      : `PARADO · cenário ${cenario.nome}`;
  }
  requestAnimationFrame(quadroAnimacao);
}

cena.escalaVisual = ui.escalaVisual;
mudarCamera('livre');
carregarCenario(cenario);
requestAnimationFrame(quadroAnimacao);
