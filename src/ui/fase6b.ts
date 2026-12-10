import GUI from 'lil-gui';
import {
  ArrowHelper,
  BufferGeometry,
  Float32BufferAttribute,
  Group,
  Line,
  LineBasicMaterial,
  Mesh,
  MeshStandardMaterial,
  SphereGeometry,
  Vector3,
} from 'three';
import { Cena3D, type NomeCamera } from '../render/cena3d';
import { MapaCrencaVisual } from '../render/mapaCrenca3d';
import { criarDroneVisual } from '../render/modeloDrone';
import { TrajetoriaVisual } from '../render/trajetoria3d';
import { VoxelsVisual } from '../render/voxels3d';
import type { Vec3 } from '../core/vec3';
import {
  EpisodioDirecao,
  type AlgoritmoDirecao,
  type ResultadoDirecao,
} from '../sim/episodioDirecao';
import { LIMITES_EXPLORACAO } from '../sim/episodioExploracao';
import type { EventoNavegador } from '../sim/navegadorDinamico';
import { Acumulador } from '../sim/relogio';
import { FREQ_FISICA_3D } from '../sim/simulador3d';
import { BUG_PADRAO } from '../planning/bug';
import type { ResultadoTrajetoria } from '../planning/trajetoriaSegura';
import type { Varredura } from '../perception/lidar';
import { CENARIOS_DIRECAO, cenarioBecoEmU, type Cenario } from '../world/cenario';
import { focoEmCampoDeTexto } from './entrada';
import '../estilo.css';

// Fase extra: o drone só sabe a DIREÇÃO do destino (bússola) e descobre o
// mapa com o LIDAR. Esta camada só liga as peças: bússola e marcador em
// src/perception, meta virtual e Bug em src/planning, episódio em src/sim.

const areaCena = document.querySelector<HTMLElement>('#area-cena');
const info = document.querySelector<HTMLElement>('#info');
const status = document.querySelector<HTMLElement>('#status');
const diario = document.querySelector<HTMLElement>('#diario');
if (!areaCena) throw new Error('Elementos da página não encontrados');

const cena = new Cena3D(areaCena);
const voxels = new VoxelsVisual();
const desenhoTrajetoria = new TrajetoriaVisual();
const desenhoMapa = new MapaCrencaVisual();
cena.mundoENU.add(voxels.raiz, desenhoTrajetoria.raiz, desenhoMapa.raiz);

// Peças só desta página: drone do Bug, rastros, seta da bússola e meta virtual.
const extras = new Group();
cena.mundoENU.add(extras);
const droneBug = criarDroneVisual();
droneBug.raiz.visible = false;
extras.add(droneBug.raiz);
const COR_MAPA = 0x12a594;
const COR_BUG = 0xe5484d;
const seta = new ArrowHelper(new Vector3(1, 0, 0), new Vector3(), 0.8, 0xffd23f, 0.15, 0.08);
seta.visible = false;
extras.add(seta);
const esferaMeta = new Mesh(
  new SphereGeometry(0.12, 16, 12),
  new MeshStandardMaterial({ color: 0xffd23f, transparent: true, opacity: 0.7 }),
);
esferaMeta.visible = false;
extras.add(esferaMeta);
const rastros = { mapa: novaLinha(COR_MAPA), bug: novaLinha(COR_BUG) };
extras.add(rastros.mapa, rastros.bug);

function novaLinha(cor: number): Line {
  const l = new Line(new BufferGeometry(), new LineBasicMaterial({ color: cor }));
  l.frustumCulled = false;
  return l;
}

function definirRastro(l: Line, pontos: readonly Vec3[]): void {
  const pos: number[] = [];
  for (const p of pontos) pos.push(p.x, p.y, p.z);
  l.geometry.dispose();
  l.geometry = new BufferGeometry();
  l.geometry.setAttribute('position', new Float32BufferAttribute(pos, 3));
}

const CAMERAS: Record<string, NomeCamera> = { Livre: 'livre', Seguir: 'seguir', FPV: 'fpv' };
const MODOS: Record<string, 'mapa' | 'bug' | 'os-dois'> = {
  'Mapa + meta virtual (D17)': 'mapa',
  'Bug de bússola': 'bug',
  'Os dois ao mesmo tempo': 'os-dois',
};

const ui = {
  pronto: 'Beco em U',
  modo: 'os-dois' as 'mapa' | 'bug' | 'os-dois',
  seed: 1,
  camera: 'livre' as NomeCamera,
  velocidade: 1,
  pausado: false,
  escalaVisual: 3,
  ruidoBussola: 0,
  alcanceMarcador: 6,
  vMax: LIMITES_EXPLORACAO.vMax,
  vBug: 1,
  mostrarNuvem: true,
  mostrarFeixes: false,
  mostrarCrenca: true,
  opacidadeMundo: 0.12,
  nBenchmark: 10,
};

let cenario: Cenario = cenarioBecoEmU();
let eps: { mapa: EpisodioDirecao | null; bug: EpisodioDirecao | null } = {
  mapa: null,
  bug: null,
};
let voando = false;
let eventosMostrados = 0;
let trajetoriaDesenhada: ResultadoTrajetoria | null = null;
let varreduraDesenhada: Varredura | null = null;

function mostrarStatus(texto: string, tipo: 'ok' | 'erro' | '' = ''): void {
  if (!status) return;
  status.textContent = texto;
  status.className = tipo;
}

const TEXTO_RESULTADO: Record<ResultadoDirecao, string> = {
  voando: 'voando',
  chegou: 'chegou',
  'bateu-parede': 'bateu numa parede',
  'sem-caminho': 'sem caminho',
  'tempo-esgotado': 'tempo esgotado (andou em círculos?)',
};

const NOME_ALG: Record<AlgoritmoDirecao, string> = { mapa: 'Mapa', bug: 'Bug' };

// ------------------------------------------------------------------ ações

function novoEpisodio(algoritmo: AlgoritmoDirecao, seed = ui.seed): EpisodioDirecao {
  return new EpisodioDirecao(
    { ...cenario, mundo: cenario.mundo.clonar() },
    {
      algoritmo,
      seed,
      bussola: { ruidoGraus: ui.ruidoBussola, alcanceMarcador: ui.alcanceMarcador },
      bug: { ...BUG_PADRAO, vMax: ui.vBug },
      navegador: {
        limites: { ...LIMITES_EXPLORACAO, vMax: ui.vMax },
      },
    },
  );
}

function limparDesenho(): void {
  cena.limparRastro();
  desenhoTrajetoria.limpar();
  desenhoMapa.limpar();
  voxels.definirCaminho([], []);
  definirRastro(rastros.mapa, []);
  definirRastro(rastros.bug, []);
  seta.visible = false;
  esferaMeta.visible = false;
  droneBug.raiz.visible = false;
  trajetoriaDesenhada = null;
  varreduraDesenhada = null;
  eventosMostrados = 0;
  if (diario) diario.textContent = '';
}

function voar(): void {
  limparDesenho();
  eps = {
    mapa: ui.modo === 'bug' ? null : novoEpisodio('mapa'),
    bug: ui.modo === 'mapa' ? null : novoEpisodio('bug'),
  };
  acumulador.reiniciar();
  voando = true;
  mostrarStatus(
    `Voando: o drone só sabe para que lado fica o destino (seed ${ui.seed}).` +
      (ui.modo === 'os-dois' ? ' Verde = mapa + meta virtual; vermelho = Bug.' : ''),
    'ok',
  );
}

function parar(): void {
  voando = false;
  eps = { mapa: null, bug: null };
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
  mostrarStatus(
    `Cenário "${c.nome}" carregado. O drone não conhece o mapa nem onde fica o destino. Clique em "Voar" (V).`,
  );
}

function mudarCamera(nome: NomeCamera): void {
  ui.camera = nome;
  cena.camera = nome;
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

// ------------------------------------------------------------- benchmark
// Os dois algoritmos, seeds 1…N, no cenário atual, sem desenhar.

let benchmark: {
  seed: number;
  alg: AlgoritmoDirecao;
  ep: EpisodioDirecao;
  res: Record<AlgoritmoDirecao, { ok: number; tempos: number[]; dist: number[] }>;
} | null = null;

function rodarBenchmark(): void {
  parar();
  benchmark = {
    seed: 1,
    alg: 'mapa',
    ep: novoEpisodio('mapa', 1),
    res: { mapa: { ok: 0, tempos: [], dist: [] }, bug: { ok: 0, tempos: [], dist: [] } },
  };
}

function passoBenchmark(): void {
  const b = benchmark;
  if (!b) return;
  const limite = performance.now() + 30;
  while (performance.now() < limite) {
    b.ep.avancar(250);
    if (!b.ep.terminou) continue;
    const r = b.res[b.alg];
    if (b.ep.resultado === 'chegou') {
      r.ok++;
      r.tempos.push(b.ep.tempo);
      r.dist.push(b.ep.distanciaVoada);
    }
    if (b.seed >= ui.nBenchmark && b.alg === 'bug') {
      const media = (xs: number[]) => xs.reduce((s, x) => s + x, 0) / Math.max(1, xs.length);
      const linha = (a: AlgoritmoDirecao) =>
        `${NOME_ALG[a]}: chegou em ${b.res[a].ok} de ${ui.nBenchmark}, ` +
        `${media(b.res[a].tempos).toFixed(1)} s e ${media(b.res[a].dist).toFixed(1)} m em média`;
      mostrarStatus(
        `Benchmark (${cenario.nome}). ${linha('mapa')} · ${linha('bug')}.`,
        b.res.mapa.ok === ui.nBenchmark ? 'ok' : '',
      );
      benchmark = null;
      return;
    }
    if (b.seed >= ui.nBenchmark) {
      b.alg = 'bug';
      b.seed = 1;
    } else b.seed++;
    b.ep = novoEpisodio(b.alg, b.seed);
  }
  mostrarStatus(`Benchmark: ${NOME_ALG[b.alg]}, episódio ${b.seed} de ${ui.nBenchmark}…`);
}

// ------------------------------------------------------------------ painel
const gui = new GUI({
  title: 'Fase extra: só a direção do destino',
  container: document.querySelector('#gui')!,
});

const pastaVoo = gui.addFolder('Voo');
pastaVoo.add({ voar }, 'voar').name('▶ Voar (V)');
pastaVoo.add({ parar }, 'parar').name('Parar (R)');
pastaVoo.add(ui, 'modo', MODOS).name('algoritmo');
pastaVoo.add(ui, 'camera', CAMERAS).name('câmera (C)').onChange(mudarCamera).listen();
pastaVoo.add(ui, 'velocidade', [0.25, 0.5, 1, 2, 4]).name('velocidade');
pastaVoo.add(ui, 'pausado').name('pausar (espaço)').listen();
pastaVoo
  .add(ui, 'escalaVisual', 1, 8, 0.5)
  .name('drone desenhado N× maior')
  .onChange((v: number) => (cena.escalaVisual = v));
pastaVoo
  .add(ui, 'pronto', Object.keys(CENARIOS_DIRECAO))
  .name('cenário')
  .onChange((nome: string) => carregarCenario((CENARIOS_DIRECAO[nome] ?? cenarioBecoEmU)()));
pastaVoo.add(ui, 'seed', 1, 9999, 1).name('seed do ruído').listen();

const pastaSens = gui.addFolder('Bússola e marcador (vale no próximo voo)');
pastaSens.add(ui, 'ruidoBussola', 0, 20, 1).name('ruído da bússola σ (°)');
pastaSens.add(ui, 'alcanceMarcador', 1, 10, 0.5).name('alcance do marcador (m)');

const pastaNav = gui.addFolder('Velocidades (vale no próximo voo)');
pastaNav.add(ui, 'vMax', 0.5, 3, 0.25).name('mapa: vel. máx. (m/s)');
pastaNav.add(ui, 'vBug', 0.25, 2, 0.25).name('Bug: velocidade (m/s)');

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
pastaVer
  .add(ui, 'opacidadeMundo', 0, 1, 0.01)
  .name('mundo verdadeiro (opacidade)')
  .onChange((v: number) => voxels.opacidadeMundo(v));

const pastaBench = gui.addFolder('Benchmark (mapa × Bug)');
pastaBench.close();
pastaBench.add(ui, 'nBenchmark', [5, 10, 20]).name('episódios');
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

window.addEventListener('resize', () => cena.redimensionar());
cena.redimensionar();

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

/** O episódio "principal" (o que tem mapa, se houver) é o drone da Cena3D. */
function principal(): EpisodioDirecao | null {
  return eps.mapa ?? eps.bug;
}

function desenharEpisodios(): void {
  const e = principal();
  if (!e) return;
  if (e.ultimaVarredura && e.ultimaVarredura !== varreduraDesenhada) {
    varreduraDesenhada = e.ultimaVarredura;
    desenhoMapa.adicionarVarredura(varreduraDesenhada, e.cenario.mundo.limites.max.z);
    desenhoMapa.atualizarMapa(e.mapa, false);
    desenhoMapa.mostrar({
      nuvem: ui.mostrarNuvem,
      feixes: ui.mostrarFeixes,
      crenca: ui.mostrarCrenca,
    });
    // seta da bússola saindo do drone principal
    const p = e.sim.estado.pos_W;
    const d = e.direcao_W;
    seta.position.set(p.x, p.y, p.z);
    seta.setDirection(new Vector3(d.x, d.y, d.z));
    seta.visible = true;
    if (eps.mapa) definirRastro(rastros.mapa, eps.mapa.rastro);
    if (eps.bug) definirRastro(rastros.bug, eps.bug.rastro);
  }

  const m = eps.mapa;
  if (m?.navegador) {
    const cel = m.meta.celula;
    esferaMeta.visible = cel !== null && m.fase === 'explorando';
    if (cel) {
      const c = m.mapa.grade.centro(cel);
      esferaMeta.position.set(c.x, c.y, c.z);
      (esferaMeta.material as MeshStandardMaterial).color.set(
        m.meta.tipo === 'fronteira' ? 0xb07cff : 0xffd23f,
      );
    }
    const nav = m.navegador;
    if (nav.trajetoriaAtual && nav.trajetoriaAtual !== trajetoriaDesenhada) {
      trajetoriaDesenhada = nav.trajetoriaAtual;
      desenharTrajetoria(trajetoriaDesenhada);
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

  // drone do Bug (o segundo, quando os dois voam juntos)
  const b = eps.mapa ? eps.bug : null;
  droneBug.raiz.visible = b !== null;
  if (b) {
    const s = b.sim.estado;
    droneBug.raiz.position.set(s.pos_W.x, s.pos_W.y, s.pos_W.z);
    droneBug.raiz.quaternion.set(s.q_WB.x, s.q_WB.y, s.q_WB.z, s.q_WB.w);
    droneBug.raiz.scale.setScalar(ui.escalaVisual);
    droneBug.girarHelices(0.016, s.motores);
  }
}

function textoFim(e: EpisodioDirecao): string {
  const extra =
    e.config.algoritmo === 'mapa'
      ? `, ${e.trocasDeMeta} metas virtuais (${e.metasFronteira} fronteiras)`
      : `, ${e.bug?.contornos ?? 0} contornos`;
  const marcador =
    e.tempoMarcador !== null ? `, viu o marcador em ${e.tempoMarcador.toFixed(1)} s` : '';
  return (
    `${NOME_ALG[e.config.algoritmo]}: ${TEXTO_RESULTADO[e.resultado]} em ${e.tempo.toFixed(1)} s, ` +
    `voou ${e.distanciaVoada.toFixed(1)} m${marcador}${extra}`
  );
}

// ------------------------------------------------------------------ laço
const acumulador = new Acumulador(1 / FREQ_FISICA_3D);
let anterior = performance.now();

function quadroAnimacao(agora: number): void {
  const decorrido = Math.min((agora - anterior) / 1000, 0.1);
  anterior = agora;
  passoBenchmark();

  const lista = [eps.mapa, eps.bug].filter((x): x is EpisodioDirecao => x !== null);
  if (voando && !ui.pausado && lista.length > 0) {
    const n = acumulador.passos(decorrido * ui.velocidade);
    for (const e of lista) e.avancar(n);
    if (lista.every((e) => e.terminou)) {
      voando = false;
      const ok = lista.every((e) => e.resultado === 'chegou');
      mostrarStatus(lista.map(textoFim).join(' · ') + '.', ok ? 'ok' : 'erro');
      for (const e of lista) definirRastro(rastros[e.config.algoritmo], e.rastro);
    }
  }
  desenharEpisodios();

  const e = principal();
  const s = e?.sim.estado;
  if (s && e) {
    cena.desenhar(s.pos_W, s.q_WB, null, s.motores, voando && !ui.pausado ? decorrido : 0, false);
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

  if (info) {
    info.textContent =
      lista.length > 0
        ? lista
            .map((x) => {
              const estado =
                x.config.algoritmo === 'mapa'
                  ? `${x.fase === 'final' ? 'marcador à vista' : `meta: ${x.meta.tipo}`} · ${x.navegador?.estado}`
                  : `${x.fase === 'final' ? 'marcador à vista' : (x.bug?.estado ?? '')}`;
              return `${NOME_ALG[x.config.algoritmo]}: t = ${x.tempo.toFixed(1)} s · ${estado} · ${x.distanciaVoada.toFixed(1)} m`;
            })
            .join('  |  ') + (ui.pausado ? ' · PAUSADO' : '')
        : `PARADO · cenário ${cenario.nome}`;
  }
  requestAnimationFrame(quadroAnimacao);
}

cena.escalaVisual = ui.escalaVisual;
mudarCamera('livre');
carregarCenario(cenario);
requestAnimationFrame(quadroAnimacao);
