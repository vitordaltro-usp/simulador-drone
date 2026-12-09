import GUI from 'lil-gui';
import { LIDAR_PADRAO, PRESETS_LIDAR, type ConfigLidar } from '../perception/lidar';
import type { QualidadeMapa } from '../perception/mapaOcupacao';
import { Cena3D, type NomeCamera } from '../render/cena3d';
import { MapaCrencaVisual } from '../render/mapaCrenca3d';
import { TrajetoriaVisual } from '../render/trajetoria3d';
import { VoxelsVisual } from '../render/voxels3d';
import {
  EpisodioExploracao,
  LIMITES_EXPLORACAO,
  MARGEM_EXPLORACAO,
  type ResultadoExploracao,
} from '../sim/episodioExploracao';
import type { EventoNavegador } from '../sim/navegadorDinamico';
import { Acumulador } from '../sim/relogio';
import { FREQ_FISICA_3D } from '../sim/simulador3d';
import { Telemetria } from '../sim/telemetria';
import type { ResultadoTrajetoria } from '../planning/trajetoriaSegura';
import type { Varredura } from '../perception/lidar';
import { CENARIOS_PRONTOS, cenarioDeJSON, cenarioLabirinto, type Cenario } from '../world/cenario';
import { focoEmCampoDeTexto } from './entrada';
import { GraficoTelemetria } from './graficos';
import '../estilo.css';

// Fase 6: LIDAR e ambiente desconhecido. Esta camada só liga as peças:
// raycasting em src/world, LIDAR e mapa de ocupação em src/perception,
// navegador (o da Fase 5) e episódio em src/sim, desenho em src/render.

const AMOSTRAS_POR_S = 50;
const DIVISOR_TELEMETRIA = FREQ_FISICA_3D / AMOSTRAS_POR_S;
const CANAIS = ['t', 'vel', 'velRef', 'descobertas', 'acerto'] as const;

const areaCena = document.querySelector<HTMLElement>('#area-cena');
const areaGraficos = document.querySelector<HTMLElement>('#graficos');
const info = document.querySelector<HTMLElement>('#info');
const status = document.querySelector<HTMLElement>('#status');
const diario = document.querySelector<HTMLElement>('#diario');
if (!areaCena || !areaGraficos) throw new Error('Elementos da página não encontrados');

const cena = new Cena3D(areaCena);
const voxels = new VoxelsVisual();
const desenhoTrajetoria = new TrajetoriaVisual();
const desenhoMapa = new MapaCrencaVisual();
cena.mundoENU.add(voxels.raiz, desenhoTrajetoria.raiz, desenhoMapa.raiz);
const telemetria = new Telemetria(CANAIS, 60 * AMOSTRAS_POR_S);

const CAMERAS: Record<string, NomeCamera> = { Livre: 'livre', Seguir: 'seguir', FPV: 'fpv' };

const ui = {
  pronto: 'Labirinto',
  seed: 1,
  camera: 'livre' as NomeCamera,
  velocidade: 1,
  pausado: false,
  escalaVisual: 3,
  preset: '3D, 16 canais (padrão)',
  feixesHorizontais: LIDAR_PADRAO.feixesHorizontais,
  canais: LIDAR_PADRAO.canais,
  alcance: LIDAR_PADRAO.alcance,
  ruido: LIDAR_PADRAO.ruido,
  vMax: LIMITES_EXPLORACAO.vMax,
  margem: MARGEM_EXPLORACAO,
  exigirVisto: true,
  mostrarNuvem: true,
  mostrarFeixes: true,
  mostrarCrenca: true,
  mostrarLivres: false,
  opacidadeMundo: 0.12,
  mostrarCspace: false,
  nBenchmark: 10,
};

let cenario: Cenario = cenarioLabirinto();
let ep: EpisodioExploracao | null = null;
let voando = false;
let eventosMostrados = 0;
let trajetoriaDesenhada: ResultadoTrajetoria | null = null;
let varreduraDesenhada: Varredura | null = null;
let qualidade: QualidadeMapa | null = null;
let proximaQualidade = 0;

function mostrarStatus(texto: string, tipo: 'ok' | 'erro' | '' = ''): void {
  if (!status) return;
  status.textContent = texto;
  status.className = tipo;
}

const TEXTO_RESULTADO: Record<ResultadoExploracao, string> = {
  voando: 'voando',
  chegou: 'chegou',
  'bateu-parede': 'bateu numa parede',
  'sem-caminho': 'sem caminho',
  'tempo-esgotado': 'tempo esgotado',
};

const pct = (a: number, b: number) => (b > 0 ? (100 * a) / b : 100);

function textoQualidade(q: QualidadeMapa): string {
  return (
    `mapa: ${pct(q.acertos, q.conhecidas).toFixed(1)}% das células conhecidas certas, ` +
    `${pct(q.superficiesVistasDescobertas, q.superficiesVistas).toFixed(0)}% das paredes à vista marcadas ` +
    `(${pct(q.superficiesDescobertas, q.superficies).toFixed(0)}% de todas), ` +
    `${q.falsasParedes} paredes falsas, ${q.falsosLivres} falsos livres`
  );
}

// ------------------------------------------------------------------ ações

function configLidar(): ConfigLidar {
  const base = PRESETS_LIDAR[ui.preset] ?? LIDAR_PADRAO;
  return {
    ...base,
    feixesHorizontais: ui.feixesHorizontais,
    canais: ui.canais,
    alcance: ui.alcance,
    ruido: ui.ruido,
  };
}

function novoEpisodio(seed = ui.seed): EpisodioExploracao {
  return new EpisodioExploracao(clonarCenario(cenario), {
    seed,
    lidar: configLidar(),
    navegador: {
      margem: ui.margem,
      limites: { ...LIMITES_EXPLORACAO, vMax: ui.vMax },
      ...(ui.exigirVisto ? {} : { conhecidoLivre: null }),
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
  desenhoMapa.limpar();
  voxels.definirCaminho([], []);
  voxels.definirCspace(null, null);
  trajetoriaDesenhada = null;
  varreduraDesenhada = null;
  qualidade = null;
  proximaQualidade = 0;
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
      ? `Voando sem conhecer o mapa (seed do ruído ${ui.seed}, ${ep.lidar.feixes} feixes).`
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

function carregarCenario(c: Cenario): void {
  cenario = c;
  voxels.definirMundo(c.mundo);
  voxels.opacidadeMundo(ui.opacidadeMundo);
  voxels.definirPontos(c.mundo, c.largada, c.chegada);
  parar();
  const { min, max } = c.mundo.limites;
  const [cx, cy] = [(min.x + max.x) / 2, (min.y + max.y) / 2];
  const tam = Math.max(max.x - min.x, max.y - min.y);
  cena.orbita.target.set(cx, 0, -cy + tam * 0.08);
  cena.cameraLivre.position.set(cx, tam * 1.4, -cy + tam * 0.5);
  cena.orbita.update();
  mostrarStatus(`Cenário "${c.nome}" carregado. O drone não conhece o mapa. Clique em "Voar" (V).`);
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

function aplicarPreset(nome: string): void {
  const p = PRESETS_LIDAR[nome] ?? LIDAR_PADRAO;
  ui.feixesHorizontais = p.feixesHorizontais;
  ui.canais = p.canais;
  ui.alcance = p.alcance;
  ui.ruido = p.ruido;
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

// ------------------------------------------------------------- benchmark
// Roda N episódios (seeds do ruído 1…N) no cenário atual, sem desenhar, um
// pedaço por quadro para a página não travar.

let benchmark: {
  seed: number;
  ep: EpisodioExploracao;
  contagem: Record<string, number>;
  falhas: string[];
  tempos: number[];
  acertos: number[];
  inicio: number;
} | null = null;

function rodarBenchmark(): void {
  parar();
  benchmark = {
    seed: 1,
    ep: novoEpisodio(1),
    contagem: {},
    falhas: [],
    tempos: [],
    acertos: [],
    inicio: performance.now(),
  };
}

function passoBenchmark(): void {
  const b = benchmark;
  if (!b) return;
  const limite = performance.now() + 30; // ~30 ms de CPU por quadro
  while (performance.now() < limite) {
    b.ep.avancar(250);
    if (!b.ep.terminou) continue;
    const r = b.ep.resultado;
    b.contagem[r] = (b.contagem[r] ?? 0) + 1;
    const q = b.ep.qualidade();
    b.acertos.push(pct(q.acertos, q.conhecidas));
    if (r === 'chegou') b.tempos.push(b.ep.tempo);
    else b.falhas.push(`seed ${b.seed}: ${TEXTO_RESULTADO[r]} em ${b.ep.tempo.toFixed(1)} s`);
    if (b.seed >= ui.nBenchmark) {
      const ok = b.contagem['chegou'] ?? 0;
      const media = (xs: number[]) => xs.reduce((s, x) => s + x, 0) / Math.max(1, xs.length);
      mostrarStatus(
        `Benchmark (${cenario.nome}, ${ui.preset}): chegou em ${ok} de ${ui.nBenchmark} ` +
          `(${pct(ok, ui.nBenchmark).toFixed(0)}%), tempo médio ${media(b.tempos).toFixed(1)} s, ` +
          `acerto médio do mapa ${media(b.acertos).toFixed(1)}%, em ${((performance.now() - b.inicio) / 1000).toFixed(0)} s de CPU. ` +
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
  title: 'Fase 6: LIDAR e mapa desconhecido',
  container: document.querySelector('#gui')!,
});

const pastaVoo = gui.addFolder('Voo');
pastaVoo.add({ voar }, 'voar').name('▶ Voar (V)');
pastaVoo.add({ parar }, 'parar').name('Parar (R)');
pastaVoo.add(ui, 'camera', CAMERAS).name('câmera (C)').onChange(mudarCamera).listen();
pastaVoo.add(ui, 'velocidade', [0.25, 0.5, 1, 2, 4]).name('velocidade');
pastaVoo.add(ui, 'pausado').name('pausar (espaço)').listen();
pastaVoo
  .add(ui, 'escalaVisual', 1, 8, 0.5)
  .name('drone desenhado N× maior')
  .onChange((v: number) => (cena.escalaVisual = v));
pastaVoo
  .add(ui, 'pronto', Object.keys(CENARIOS_PRONTOS))
  .name('cenário')
  .onChange((nome: string) => carregarCenario((CENARIOS_PRONTOS[nome] ?? cenarioLabirinto)()));
pastaVoo.add({ abrir: () => seletorArquivo.click() }, 'abrir').name('Abrir cenário JSON…');
pastaVoo.add(ui, 'seed', 1, 9999, 1).name('seed do ruído').listen();

const pastaLidar = gui.addFolder('LIDAR (vale no próximo voo)');
pastaLidar.add(ui, 'preset', Object.keys(PRESETS_LIDAR)).name('sensor').onChange(aplicarPreset);
pastaLidar.add(ui, 'feixesHorizontais', 8, 360, 1).name('feixes por volta');
pastaLidar.add(ui, 'canais', 1, 32, 1).name('canais (camadas)');
pastaLidar.add(ui, 'alcance', 1, 15, 0.5).name('alcance (m)');
pastaLidar.add(ui, 'ruido', 0, 0.1, 0.005).name('ruído σ (m)');

const pastaNav = gui.addFolder('Navegação (vale no próximo voo)');
pastaNav.add(ui, 'vMax', 0.5, 4, 0.25).name('velocidade máx. (m/s)');
pastaNav.add(ui, 'margem', 0.1, 0.4, 0.05).name('margem (m)');
pastaNav.add(ui, 'exigirVisto').name('só entrar onde já viu livre');

const pastaVer = gui.addFolder('Mostrar');
pastaVer
  .add(ui, 'mostrarNuvem')
  .name('nuvem de pontos')
  .onChange((v: boolean) => desenhoMapa.mostrar({ nuvem: v }));
pastaVer
  .add(ui, 'mostrarFeixes')
  .name('feixes (1 a cada 6)')
  .onChange((v: boolean) => desenhoMapa.mostrar({ feixes: v }));
pastaVer
  .add(ui, 'mostrarCrenca')
  .name('mapa de crença')
  .onChange((v: boolean) => desenhoMapa.mostrar({ crenca: v }));
pastaVer.add(ui, 'mostrarLivres').name('células vistas livres');
pastaVer
  .add(ui, 'opacidadeMundo', 0, 1, 0.01)
  .name('mundo verdadeiro (opacidade)')
  .onChange((v: number) => voxels.opacidadeMundo(v));
pastaVer
  .add(ui, 'mostrarCspace')
  .name('margem (C-space)')
  .onChange((v: boolean) => voxels.mostrar({ cspace: v }));

const pastaBench = gui.addFolder('Benchmark');
pastaBench.close();
pastaBench.add(ui, 'nBenchmark', [5, 10, 20, 50]).name('episódios');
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
  else if (ev.code === 'KeyR') parar();
  else if (ev.code === 'KeyM') {
    ui.opacidadeMundo = ui.opacidadeMundo > 0.5 ? 0.12 : 1;
    voxels.opacidadeMundo(ui.opacidadeMundo);
    gui.controllersRecursive().forEach((c) => c.updateDisplay());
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
        titulo: 'Mapa construído × mundo verdadeiro',
        unidade: '%',
        series: [
          { rotulo: 'paredes à vista marcadas', cor: '#12a594' },
          { rotulo: 'células conhecidas certas', cor: '#ffd23f', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['descobertas', 'acerto'],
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
  desenhoTrajetoria.definir(pontos, vel, ui.vMax, []);
}

function desenharEpisodio(e: EpisodioExploracao): void {
  const nav = e.navegador;
  // Nuvem e mapa mudam a cada varredura (10 Hz).
  if (e.ultimaVarredura && e.ultimaVarredura !== varreduraDesenhada) {
    varreduraDesenhada = e.ultimaVarredura;
    desenhoMapa.adicionarVarredura(varreduraDesenhada, e.cenario.mundo.limites.max.z);
    desenhoMapa.atualizarMapa(e.mapa, ui.mostrarLivres);
    desenhoMapa.mostrar({
      nuvem: ui.mostrarNuvem,
      feixes: ui.mostrarFeixes,
      crenca: ui.mostrarCrenca,
    });
  }

  // Trajetória e caminho mudam só quando há plano novo.
  if (nav.trajetoriaAtual && nav.trajetoriaAtual !== trajetoriaDesenhada) {
    trajetoriaDesenhada = nav.trajetoriaAtual;
    desenharTrajetoria(trajetoriaDesenhada);
    const t = nav.ultimaTentativa;
    if (t?.plano) {
      voxels.definirCaminho([], t.plano.waypoints_W);
      voxels.definirCspace(t.crenca.clonar(), t.plano.cspace);
      voxels.mostrar({ cspace: ui.mostrarCspace });
    }
  }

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
      if (e.tempo >= proximaQualidade) {
        qualidade = e.qualidade();
        proximaQualidade = e.tempo + 0.5;
      }
      if (e.sim.passos % DIVISOR_TELEMETRIA === 0 && qualidade) {
        const s = e.sim.estado;
        const vr = e.sim.referenciaAtual.vel_W;
        telemetria.registrar({
          t: e.tempo,
          vel: Math.hypot(s.vel_W.x, s.vel_W.y, s.vel_W.z),
          velRef: vr ? Math.hypot(vr.x, vr.y, vr.z) : 0,
          descobertas: pct(qualidade.superficiesVistasDescobertas, qualidade.superficiesVistas),
          acerto: pct(qualidade.acertos, qualidade.conhecidas),
        });
      }
    }
    if (e.terminou) {
      voando = false;
      const nav = e.navegador;
      qualidade = e.qualidade();
      mostrarStatus(
        `${TEXTO_RESULTADO[e.resultado]} em ${e.tempo.toFixed(1)} s · voou ${e.distanciaVoada.toFixed(1)} m · ` +
          `${nav.replanejamentosMapa} replanejamentos por parede nova · ` +
          `${nav.vezesSemVisao} freadas por não ter visto · ${textoQualidade(qualidade)}.`,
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
    const msPorVarredura = e ? e.msPercepcao / Math.max(1, e.mapa.varreduras) : 0;
    info.textContent = e
      ? `${voando ? 'VOANDO' : 'FIM'} · t = ${e.tempo.toFixed(1)} s · estado: ${nav!.estado} · ` +
        `|v| = ${Math.hypot(e.sim.estado.vel_W.x, e.sim.estado.vel_W.y, e.sim.estado.vel_W.z).toFixed(2)} m/s · ` +
        `${e.paredesNovas} paredes descobertas · ${nav!.replanejamentosMapa} replanejamentos · ` +
        `LIDAR + mapa: ${msPorVarredura.toFixed(1)} ms por varredura` +
        (ui.pausado ? ' · PAUSADO' : '')
      : `PARADO · cenário ${cenario.nome}`;
  }
  requestAnimationFrame(quadroAnimacao);
}

cena.escalaVisual = ui.escalaVisual;
mudarCamera('livre');
carregarCenario(cenario);
requestAnimationFrame(quadroAnimacao);
