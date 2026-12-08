import GUI from 'lil-gui';
import { MOUSE } from 'three';
import { paraEuler } from '../core/quat';
import { distancia } from '../core/vec3';
import type { NomeHeuristica } from '../planning/aEstrela';
import { inflar } from '../planning/inflacao';
import { OPCOES_PLANEJADOR_PADRAO, planejar, type Plano } from '../planning/planejador';
import { Cena3D, type NomeCamera } from '../render/cena3d';
import { VoxelsVisual } from '../render/voxels3d';
import { TrajetoriaVisual } from '../render/trajetoria3d';
import {
  LIMITES_TRAJETORIA_PADRAO,
  picos,
  type LimitesTrajetoria,
} from '../planning/limitesTrajetoria';
import type { ResultadoTrajetoria } from '../planning/trajetoriaSegura';
import type { OrdemTrajetoria } from '../planning/trajetoria';
import { estadoInicialCenario, iniciarVoo, iniciarVooSuave } from '../sim/navegacao';
import { Acumulador } from '../sim/relogio';
import { CANAIS_3D, FREQ_FISICA_3D, Simulador3D, type Canal3D } from '../sim/simulador3d';
import { Telemetria } from '../sim/telemetria';
import {
  CENARIOS_PRONTOS,
  cenarioDeJSON,
  cenarioLabirinto,
  cenarioParaJSON,
  type Cenario,
} from '../world/cenario';
import { ind3, mesmaCelula, reamostrar, type Indice3 } from '../world/gradeVoxels';
import { focoEmCampoDeTexto } from './entrada';
import { GraficoTelemetria } from './graficos';
import '../estilo.css';

// Fase 4: o editor e o A* da Fase 3 + trajetória minimum snap e voo sem parar.
// Esta camada só liga as peças; trajetória em src/planning, seguidor em src/sim.

const RAD = Math.PI / 180;
const AMOSTRAS_POR_S = 50;
const DIVISOR_TELEMETRIA = FREQ_FISICA_3D / AMOSTRAS_POR_S;

const sim = new Simulador3D();
const acumulador = new Acumulador(sim.dt);
const telemetria = new Telemetria(CANAIS_3D, 30 * AMOSTRAS_POR_S);

const areaCena = document.querySelector<HTMLElement>('#area-cena');
const areaGraficos = document.querySelector<HTMLElement>('#graficos');
const info = document.querySelector<HTMLElement>('#info');
const status = document.querySelector<HTMLElement>('#status');
if (!areaCena || !areaGraficos) throw new Error('Elementos da página não encontrados');
const cena = new Cena3D(areaCena);
const voxels = new VoxelsVisual();
cena.mundoENU.add(voxels.raiz);
const desenhoTrajetoria = new TrajetoriaVisual();
cena.mundoENU.add(desenhoTrajetoria.raiz);

// ------------------------------------------------------------------ estado
type Ferramenta = 'camera' | 'bloco' | 'apagar' | 'largada' | 'chegada';
const FERRAMENTAS: Record<string, Ferramenta> = {
  'Só câmera': 'camera',
  'Adicionar blocos': 'bloco',
  'Apagar blocos': 'apagar',
  'Mover largada': 'largada',
  'Mover chegada': 'chegada',
};
const CAMERAS: Record<string, NomeCamera> = { Livre: 'livre', Seguir: 'seguir', FPV: 'fpv' };

let cenario: Cenario = cenarioLabirinto();
let plano: Plano | null = null;
let resultadoTraj: ResultadoTrajetoria | null = null;
let voando = false;

type Seguimento = 'suave' | 'parando';
const SEGUIMENTOS: Record<string, Seguimento> = {
  'Trajetória suave (Fase 4)': 'suave',
  'Parando em cada waypoint (Fase 3)': 'parando',
};
const ORDENS: Record<string, OrdemTrajetoria> = {
  'Minimum snap (grau 7)': 4,
  'Minimum jerk (grau 5)': 3,
};
/** Predefinições de limites: do passeio ao "FPV". */
const PERFIS: Record<string, Pick<LimitesTrajetoria, 'vMax' | 'aMax' | 'inclinacaoMax'>> = {
  Passeio: { vMax: 1, aMax: 2, inclinacaoMax: 15 * RAD },
  Padrão: {
    vMax: LIMITES_TRAJETORIA_PADRAO.vMax,
    aMax: LIMITES_TRAJETORIA_PADRAO.aMax,
    inclinacaoMax: LIMITES_TRAJETORIA_PADRAO.inclinacaoMax,
  },
  FPV: { vMax: 5, aMax: 8, inclinacaoMax: 45 * RAD },
};

const ui = {
  ferramenta: 'bloco' as Ferramenta,
  alturaPincel: 6,
  apagarColuna: true,
  pronto: 'Labirinto',
  resolucao: 0.5,
  margem: OPCOES_PLANEJADOR_PADRAO.margem,
  heuristica: 'octil' as NomeHeuristica,
  mostrarCspace: true,
  mostrarExpandidas: false,
  mostrarBruto: false,
  camera: 'livre' as NomeCamera,
  velocidade: 1,
  pausado: false,
  escalaVisual: 3,
  seguimento: 'suave' as Seguimento,
  ordem: 4 as OrdemTrajetoria,
  perfil: 'Padrão',
  vMax: LIMITES_TRAJETORIA_PADRAO.vMax,
  aMax: LIMITES_TRAJETORIA_PADRAO.aMax,
  inclinacaoMaxGraus: Math.round(LIMITES_TRAJETORIA_PADRAO.inclinacaoMax / RAD),
  feedforward: true,
  mostrarTrajetoria: true,
};

function mostrarStatus(texto: string, tipo: 'ok' | 'erro' | '' = ''): void {
  if (!status) return;
  status.textContent = texto;
  status.className = tipo;
}

const MOTIVOS: Record<Plano['motivo'], string> = {
  ok: 'caminho encontrado',
  'largada-bloqueada': 'a largada está dentro de um obstáculo (ou da margem de segurança)',
  'chegada-bloqueada': 'a chegada está dentro de um obstáculo (ou da margem de segurança)',
  'sem-caminho': 'não existe caminho com essa margem de segurança',
  limite: 'o A* desistiu (limite de expansões)',
};

// ------------------------------------------------------------------ ações

/** Volta ao modo edição: drone parado na largada, sem plano. */
function modoEdicao(): void {
  voando = false;
  plano = null;
  sim.mundo = cenario.mundo;
  sim.definirMissao(null);
  sim.reiniciar(estadoInicialCenario(cenario, ui.margem));
  sim.mudarModo('desarmado');
  acumulador.reiniciar();
  telemetria.limpar();
  cena.limparRastro();
  voxels.definirCaminho([], []);
  voxels.definirCspace(null, null);
  voxels.definirExpandidas(null, []);
  desenhoTrajetoria.limpar();
  resultadoTraj = null;
}

function redesenharMapa(): void {
  voxels.definirMundo(cenario.mundo);
  voxels.definirPontos(cenario.mundo, cenario.largada, cenario.chegada);
}

function carregarCenario(c: Cenario): void {
  cenario = c;
  ui.resolucao = c.mundo.resolucao;
  redesenharMapa();
  modoEdicao();
  const { min, max } = c.mundo.limites;
  // Câmera livre bem do alto, olhando o mapa todo do lado sul (Three.js: y para cima, z = −norte).
  const [cx, cy] = [(min.x + max.x) / 2, (min.y + max.y) / 2];
  const tam = Math.max(max.x - min.x, max.y - min.y);
  cena.orbita.target.set(cx, 0, -cy + tam * 0.08);
  cena.cameraLivre.position.set(cx, tam * 1.4, -cy + tam * 0.5);
  cena.orbita.update();
  mostrarStatus(`Cenário "${c.nome}" carregado. Clique em "Voar" (V).`);
  gui.controllersRecursive().forEach((x) => x.updateDisplay());
}

function desenharPlano(p: Plano): void {
  voxels.definirCspace(cenario.mundo, p.cspace);
  voxels.definirExpandidas(p.cspace, p.ordemExpansao);
  voxels.definirCaminho(p.caminhoBruto_W, p.waypoints_W);
  aplicarVisibilidade();
}

function textoPlano(p: Plano, ms: number): string {
  if (p.motivo !== 'ok')
    return `Sem plano: ${MOTIVOS[p.motivo]}. (${p.expandidas} células expandidas)`;
  return (
    `A*: ${p.expandidas} células expandidas em ${ms.toFixed(1)} ms · ` +
    `caminho na grade ${p.comprimentoBruto.toFixed(2)} m (${p.celulas.length} células) → ` +
    `simplificado ${p.comprimento.toFixed(2)} m (${p.waypoints_W.length} waypoints)`
  );
}

const opcoesPlanejador = () => ({
  margem: ui.margem,
  heuristica: ui.heuristica,
  registrarExpandidas: true,
});

/** Só planeja e desenha, sem voar (para estudar o A*). */
function apenasPlanejar(): void {
  modoEdicao();
  const t0 = performance.now();
  // Mapa de crença = cópia do mundo (na Fase 3 o drone conhece o mapa todo).
  plano = planejar(cenario.mundo.clonar(), cenario.largada, cenario.chegada, opcoesPlanejador());
  const ms = performance.now() - t0;
  desenharPlano(plano);
  mostrarStatus(textoPlano(plano, ms), plano.motivo === 'ok' ? 'ok' : 'erro');
}

const limitesTrajetoria = (): LimitesTrajetoria => ({
  ...LIMITES_TRAJETORIA_PADRAO,
  vMax: ui.vMax,
  aMax: ui.aMax,
  inclinacaoMax: ui.inclinacaoMaxGraus * RAD,
});

/** Amostra a trajetória para desenhar (linha colorida pela velocidade). */
function desenharTrajetoria(r: ResultadoTrajetoria): void {
  const tr = r.trajetoria;
  const pontos = [];
  const vel = [];
  for (let t = 0; t <= tr.duracao; t += 0.02) {
    pontos.push(tr.derivada(t, 0));
    const v = tr.derivada(t, 1);
    vel.push(Math.hypot(v.x, v.y, v.z));
  }
  pontos.push(tr.derivada(tr.duracao, 0));
  vel.push(0);
  // só os pontos que a correção de colisão inseriu (não os da subdivisão, que ficam na reta)
  const extras = r.waypoints_W.filter(
    (p) =>
      !plano?.waypoints_W.some((w, i, ws) => {
        const prox = ws[i + 1];
        if (!prox) return distancia(p, w) < 1e-9;
        // está em cima do segmento reto w → prox?
        return Math.abs(distancia(w, p) + distancia(p, prox) - distancia(w, prox)) < 1e-6;
      }),
  );
  desenhoTrajetoria.definir(pontos, vel, ui.vMax, extras);
  desenhoTrajetoria.raiz.visible = ui.mostrarTrajetoria;
}

function textoTrajetoria(r: ResultadoTrajetoria, ms: number): string {
  const p = picos(r.trajetoria);
  return (
    ` · trajetória ${ORDENS_NOME[r.trajetoria.ordem]} em ${ms.toFixed(0)} ms: ` +
    `${r.trajetoria.duracao.toFixed(1)} s, ${r.trajetoria.trechos} trechos` +
    (r.inseridos ? `, ${r.inseridos} pontos inseridos para não bater` : '') +
    ` · picos: ${p.vel.toFixed(1)} m/s, ${p.acel.toFixed(1)} m/s², ` +
    `inclinação ${(p.inclinacao / RAD).toFixed(0)}°` +
    (r.colide ? ' · ATENÇÃO: a correção não conseguiu tirar a trajetória do obstáculo' : '')
  );
}
const ORDENS_NOME: Record<OrdemTrajetoria, string> = { 4: 'minimum snap', 3: 'minimum jerk' };

function voar(): void {
  modoEdicao();
  const t0 = performance.now();
  if (ui.seguimento === 'parando') {
    plano = iniciarVoo(sim, cenario, opcoesPlanejador());
    const ms = performance.now() - t0;
    desenharPlano(plano);
    voando = plano.motivo === 'ok';
    mostrarStatus(textoPlano(plano, ms), voando ? 'ok' : 'erro');
    return;
  }
  const r = iniciarVooSuave(
    sim,
    cenario,
    opcoesPlanejador(),
    { ordem: ui.ordem, limites: limitesTrajetoria() },
    ui.feedforward,
  );
  const ms = performance.now() - t0;
  plano = r.plano;
  resultadoTraj = r.trajetoria;
  desenharPlano(plano);
  voando = plano.motivo === 'ok';
  if (resultadoTraj) desenharTrajetoria(resultadoTraj);
  mostrarStatus(
    textoPlano(plano, ms) + (resultadoTraj ? textoTrajetoria(resultadoTraj, ms) : ''),
    voando && !resultadoTraj?.colide ? 'ok' : 'erro',
  );
}

function aplicarPerfil(nome: string): void {
  const p = PERFIS[nome];
  if (!p) return;
  ui.vMax = p.vMax;
  ui.aMax = p.aMax;
  ui.inclinacaoMaxGraus = Math.round(p.inclinacaoMax / RAD);
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

function aplicarVisibilidade(): void {
  voxels.mostrar({
    cspace: ui.mostrarCspace,
    expandidas: ui.mostrarExpandidas,
    bruto: ui.mostrarBruto,
  });
}

function mudarResolucao(res: number): void {
  const antigo = cenario;
  const mundo = reamostrar(antigo.mundo, res);
  const cspace = inflar(mundo, ui.margem);
  // Largada e chegada: das células novas dentro da antiga, a mais próxima do
  // centro antigo que continue livre com a margem atual (perto de parede, a
  // célula "do meio" pode cair dentro da margem).
  const levar = (c: Indice3): Indice3 => {
    const centro = antigo.mundo.centro(c);
    const caixa = antigo.mundo.caixa(c);
    const lo = mundo.celulaDe(caixa.min);
    const hi = mundo.celulaDe({
      x: caixa.max.x - 1e-9,
      y: caixa.max.y - 1e-9,
      z: caixa.max.z - 1e-9,
    });
    let melhor = mundo.celulaDe(centro);
    let dMelhor = Infinity;
    for (let k = lo.k; k <= hi.k; k++)
      for (let j = lo.j; j <= hi.j; j++)
        for (let i = lo.i; i <= hi.i; i++) {
          if (!mundo.dentro(i, j, k) || cspace.ocupado(i, j, k)) continue;
          const d = distancia(mundo.centro(ind3(i, j, k)), centro);
          if (d < dMelhor) [melhor, dMelhor] = [ind3(i, j, k), d];
        }
    return melhor;
  };
  carregarCenario({
    nome: antigo.nome,
    mundo,
    largada: levar(antigo.largada),
    chegada: levar(antigo.chegada),
  });
}

function salvarJSON(): void {
  const texto = JSON.stringify(cenarioParaJSON(cenario));
  const url = URL.createObjectURL(new Blob([texto], { type: 'application/json' }));
  const a = document.createElement('a');
  a.href = url;
  a.download = `${cenario.nome.replace(/[^\p{L}\p{N}]+/gu, '-').toLowerCase() || 'cenario'}.json`;
  a.click();
  URL.revokeObjectURL(url);
}

const seletorArquivo = document.createElement('input');
seletorArquivo.type = 'file';
seletorArquivo.accept = '.json,application/json';
seletorArquivo.addEventListener('change', async () => {
  const arq = seletorArquivo.files?.[0];
  seletorArquivo.value = '';
  if (!arq) return;
  try {
    const c = cenarioDeJSON(JSON.parse(await arq.text()));
    carregarCenario(c);
  } catch (e) {
    mostrarStatus(`Não deu para abrir "${arq.name}": ${(e as Error).message}`, 'erro');
  }
});

function limparMapa(): void {
  cenario.mundo.limpar();
  cenario.nome = 'Meu mapa';
  redesenharMapa();
  modoEdicao();
  mostrarStatus('Mapa limpo. Desenhe com o mouse.');
}

function mudarCamera(nome: NomeCamera): void {
  ui.camera = nome;
  cena.camera = nome;
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

function mudarFerramenta(f: Ferramenta): void {
  ui.ferramenta = f;
  // Com uma ferramenta de edição, o botão esquerdo desenha; a câmera gira com o direito.
  cena.orbita.mouseButtons = {
    LEFT: f === 'camera' ? MOUSE.ROTATE : null,
    MIDDLE: MOUSE.DOLLY,
    RIGHT: f === 'camera' ? MOUSE.PAN : MOUSE.ROTATE,
  };
  if (f !== 'camera' && ui.camera !== 'livre') mudarCamera('livre');
  voxels.definirCursor(cenario.mundo, null);
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

// ------------------------------------------------------------------ painel
const gui = new GUI({
  title: 'Fase 4: trajetória suave',
  container: document.querySelector('#gui')!,
});

const pastaVoo = gui.addFolder('Voo');
pastaVoo.add({ voar }, 'voar').name('▶ Voar (V)');
pastaVoo.add({ apenasPlanejar }, 'apenasPlanejar').name('Só planejar (P)');
pastaVoo.add({ parar: modoEdicao }, 'parar').name('Parar e voltar (R)');
pastaVoo.add(ui, 'camera', CAMERAS).name('câmera (C)').onChange(mudarCamera).listen();
pastaVoo.add(ui, 'velocidade', [0.25, 0.5, 1, 2, 4]).name('velocidade');
pastaVoo.add(ui, 'pausado').name('pausar (espaço)').listen();
pastaVoo
  .add(ui, 'escalaVisual', 1, 8, 0.5)
  .name('drone desenhado N× maior')
  .onChange((v: number) => (cena.escalaVisual = v));

const pastaTraj = gui.addFolder('Trajetória');
pastaTraj.add(ui, 'seguimento', SEGUIMENTOS).name('como seguir os waypoints');
pastaTraj.add(ui, 'ordem', ORDENS).name('gerador');
pastaTraj.add(ui, 'perfil', Object.keys(PERFIS)).name('perfil de limites').onChange(aplicarPerfil);
pastaTraj.add(ui, 'vMax', 0.5, 6, 0.1).name('velocidade máx. (m/s)').listen();
pastaTraj.add(ui, 'aMax', 1, 10, 0.5).name('aceleração máx. (m/s²)').listen();
pastaTraj.add(ui, 'inclinacaoMaxGraus', 10, 50, 1).name('inclinação máx. (°)').listen();
pastaTraj.add(ui, 'feedforward').name('feedforward (vel., acel., jerk)');
pastaTraj
  .add(ui, 'mostrarTrajetoria')
  .name('mostrar trajetória')
  .onChange((v: boolean) => (desenhoTrajetoria.raiz.visible = v));

const pastaMapa = gui.addFolder('Editor de mapa');
pastaMapa.close();
pastaMapa
  .add(ui, 'ferramenta', FERRAMENTAS)
  .name('ferramenta (B/X/S/G/Q)')
  .onChange(mudarFerramenta)
  .listen();
pastaMapa.add(ui, 'alturaPincel', 1, 12, 1).name('altura do bloco (voxels)');
pastaMapa.add(ui, 'apagarColuna').name('apagar a coluna toda');
pastaMapa
  .add(ui, 'pronto', Object.keys(CENARIOS_PRONTOS))
  .name('cenário pronto')
  .onChange((nome: string) => carregarCenario((CENARIOS_PRONTOS[nome] ?? cenarioLabirinto)()));
pastaMapa
  .add(ui, 'resolucao', { '0,5 m': 0.5, '0,25 m': 0.25 })
  .name('tamanho do voxel')
  .onChange(mudarResolucao)
  .listen();
pastaMapa.add({ salvarJSON }, 'salvarJSON').name('Salvar JSON');
pastaMapa.add({ abrir: () => seletorArquivo.click() }, 'abrir').name('Abrir JSON…');
pastaMapa.add({ limparMapa }, 'limparMapa').name('Limpar mapa');

const pastaPlan = gui.addFolder('Planejador (A*)');
pastaPlan.close();
pastaPlan.add(ui, 'margem', 0, 0.5, 0.01).name('margem de segurança (m)');
pastaPlan
  .add(ui, 'heuristica', {
    'Octil (exata na grade)': 'octil',
    Euclidiana: 'euclidiana',
    'Zero (= Dijkstra)': 'zero',
  })
  .name('heurística');
pastaPlan.add(ui, 'mostrarCspace').name('mostrar margem (C-space)').onChange(aplicarVisibilidade);
pastaPlan
  .add(ui, 'mostrarExpandidas')
  .name('mostrar células expandidas')
  .onChange(aplicarVisibilidade);
pastaPlan.add(ui, 'mostrarBruto').name('mostrar caminho da grade').onChange(aplicarVisibilidade);

// ------------------------------------------------------------------ mouse
// Clique/arraste com a ferramenta ativa. Um "traço" não repete a mesma coluna.
let tracando = false;
/** camada do primeiro bloco do traço; os seguintes ficam nela */
let kTraco: number | null = null;
const feitosNoTraco = new Set<string>();

function alvoDoMouse(ev: PointerEvent) {
  return voxels.alvo(cena.raioDoPixel(ev.clientX, ev.clientY), cenario.mundo);
}

function aplicarFerramenta(ev: PointerEvent): void {
  const alvo = alvoDoMouse(ev);
  if (!alvo) return;
  const m = cenario.mundo;
  const f = ui.ferramenta;
  if (f === 'bloco') {
    const noPlano =
      kTraco === null
        ? null
        : voxels.celulaNoPlano(cena.raioDoPixel(ev.clientX, ev.clientY), m, kTraco);
    const c = kTraco === null ? alvo.vazio : noPlano;
    if (!c) return;
    kTraco = c.k;
    const chave = `${c.i},${c.j},${c.k}`;
    if (feitosNoTraco.has(chave)) return;
    feitosNoTraco.add(chave);
    // Coluna de `alturaPincel` blocos a partir da célula livre apontada.
    // Não cobre a largada nem a chegada.
    for (let k = c.k; k < c.k + ui.alturaPincel; k++) {
      const n = ind3(c.i, c.j, k);
      if (mesmaCelula(n, cenario.largada) || mesmaCelula(n, cenario.chegada)) continue;
      m.definir(c.i, c.j, k, true);
    }
  } else if (f === 'apagar') {
    const b = alvo.bloco;
    if (!b) return;
    if (ui.apagarColuna) for (let k = 0; k < m.dims.nz; k++) m.definir(b.i, b.j, k, false);
    else m.definir(b.i, b.j, b.k, false);
  } else if (f === 'largada' || f === 'chegada') {
    // No chão: altura de voo padrão (2ª camada, ~0,75 m com voxel de 0,5 m). Em cima de um bloco: logo acima dele.
    const c = alvo.bloco
      ? alvo.vazio
      : ind3(
          alvo.vazio.i,
          alvo.vazio.j,
          Math.max(alvo.vazio.k, Math.round(0.75 / m.resolucao - 0.5)),
        );
    if (!m.dentro(c.i, c.j, c.k) || m.ocupado(c.i, c.j, c.k)) return;
    if (f === 'largada') cenario.largada = c;
    else cenario.chegada = c;
  } else return;
  redesenharMapa();
  if (voando || plano) modoEdicao();
}

const canvas = cena.renderer.domElement;
canvas.addEventListener('contextmenu', (ev) => ev.preventDefault());
canvas.addEventListener('pointerdown', (ev) => {
  if (ev.button !== 0 || ui.ferramenta === 'camera') return;
  tracando = ui.ferramenta === 'bloco' || ui.ferramenta === 'apagar';
  feitosNoTraco.clear();
  kTraco = null;
  aplicarFerramenta(ev);
});
canvas.addEventListener('pointermove', (ev) => {
  if (ui.ferramenta === 'camera') return;
  if (tracando) aplicarFerramenta(ev);
  const alvo = alvoDoMouse(ev);
  const c = ui.ferramenta === 'apagar' ? (alvo?.bloco ?? null) : (alvo?.vazio ?? null);
  voxels.definirCursor(cenario.mundo, c, ui.ferramenta === 'apagar' ? 0xe5484d : 0xffffff);
});
window.addEventListener('pointerup', () => (tracando = false));

// ------------------------------------------------------------------ teclado
document.querySelector('#gui')!.addEventListener('change', (ev) => {
  const alvo = ev.target;
  if (alvo instanceof HTMLSelectElement || alvo instanceof HTMLInputElement) {
    if (!focoEmCampoDeTexto(alvo)) alvo.blur();
  }
});
const ATALHOS_FERRAMENTA: Record<string, Ferramenta> = {
  KeyB: 'bloco',
  KeyX: 'apagar',
  KeyS: 'largada',
  KeyG: 'chegada',
  KeyQ: 'camera',
};
const ORDEM_CAMERAS: NomeCamera[] = ['livre', 'seguir', 'fpv'];
window.addEventListener('keydown', (ev) => {
  if (focoEmCampoDeTexto(ev.target)) return;
  const f = ATALHOS_FERRAMENTA[ev.code];
  if (f) mudarFerramenta(f);
  else if (ev.code === 'KeyV') voar();
  else if (ev.code === 'KeyP') apenasPlanejar();
  else if (ev.code === 'KeyR') modoEdicao();
  else if (ev.code === 'Space') {
    ui.pausado = !ui.pausado;
    ev.preventDefault();
  } else if (ev.code === 'KeyC') {
    const i = ORDEM_CAMERAS.indexOf(ui.camera);
    mudarCamera(ORDEM_CAMERAS[(i + 1) % ORDEM_CAMERAS.length] ?? 'livre');
  }
});

// ------------------------------------------------------------------ gráficos
const COR = { x: '#e5484d', y: '#30a46c', z: '#3e63dd' };
const graficos: { g: GraficoTelemetria; canais: readonly Canal3D[]; fator: number }[] = [
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Posição e referência',
        unidade: 'm',
        series: [
          { rotulo: 'x', cor: COR.x },
          { rotulo: 'y', cor: COR.y },
          { rotulo: 'z', cor: COR.z },
          { rotulo: 'x ref', cor: COR.x, tracejado: true },
          { rotulo: 'y ref', cor: COR.y, tracejado: true },
          { rotulo: 'z ref', cor: COR.z, tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['x', 'y', 'z', 'xRef', 'yRef', 'zRef'],
    fator: 1,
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
    fator: 1,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Atitude (Euler Z-Y-X)',
        unidade: 'graus',
        series: [
          { rotulo: 'φ', cor: COR.x },
          { rotulo: 'θ', cor: COR.y },
          { rotulo: 'ψ', cor: COR.z },
        ],
      },
      areaGraficos,
    ),
    canais: ['phi', 'theta', 'psi'],
    fator: 1 / RAD,
  },
];

function atualizarGraficos(): void {
  const t = telemetria.serie('t');
  for (const { g, canais, fator } of graficos) {
    g.atualizar([t, ...canais.map((c) => telemetria.serie(c).map((v) => v * fator))]);
  }
}

function redimensionar(): void {
  cena.redimensionar();
  for (const { g } of graficos) g.redimensionar(areaGraficos!.clientWidth - 16);
}
window.addEventListener('resize', redimensionar);
redimensionar();

// ------------------------------------------------------------------ laço
let anterior = performance.now();
let quadro = 0;
let avisouChegada = false;

function quadroAnimacao(agora: number): void {
  const decorrido = Math.min((agora - anterior) / 1000, 0.1);
  anterior = agora;

  if (voando && !ui.pausado) {
    const n = acumulador.passos(decorrido * ui.velocidade);
    for (let i = 0; i < n; i++) {
      sim.passo();
      if (sim.passos % DIVISOR_TELEMETRIA === 0) telemetria.registrar(sim.amostra());
    }
    if (sim.colisao) {
      voando = false;
      const p = sim.colisao.pos_W;
      mostrarStatus(
        `BATEU em t = ${sim.colisao.tempo.toFixed(2)} s, em (${p.x.toFixed(2)}, ${p.y.toFixed(2)}, ${p.z.toFixed(2)}) m. ` +
          'Aumente a margem ou ajuste o mapa.',
        'erro',
      );
    } else if ((sim.missao?.terminou || sim.trajetoria?.terminou) && !avisouChegada) {
      avisouChegada = true;
      mostrarStatus(
        `Chegou em ${sim.tempo.toFixed(1)} s sem bater. ${status?.textContent ?? ''}`,
        'ok',
      );
    }
  }
  if (!voando) avisouChegada = false;

  const s = sim.estado;
  const alvo = voando ? sim.referenciaAtual.pos_W : null;
  cena.desenhar(
    s.pos_W,
    s.q_WB,
    alvo,
    s.motores,
    voando && !ui.pausado ? decorrido : 0,
    voando && quadro % 2 === 0,
  );
  if (quadro++ % 3 === 0) atualizarGraficos();

  if (info) {
    const e = paraEuler(s.q_WB);
    const v = Math.hypot(s.vel_W.x, s.vel_W.y, s.vel_W.z);
    const m = cenario.mundo;
    info.textContent =
      `${voando ? 'VOANDO' : 'EDITANDO'} · t = ${sim.tempo.toFixed(1)} s · ` +
      `pos = (${s.pos_W.x.toFixed(2)}, ${s.pos_W.y.toFixed(2)}, ${s.pos_W.z.toFixed(2)}) m · ` +
      `|v| = ${v.toFixed(2)} m/s · ψ ${(e.psi / RAD).toFixed(0)}°` +
      (sim.missao && voando
        ? ` · waypoint ${sim.missao.indice + 1}/${sim.missao.pontos.length}`
        : '') +
      (sim.trajetoria && voando
        ? ` · ${sim.trajetoria.etapa} ${sim.trajetoria.tTraj.toFixed(1)}/${sim.trajetoria.trajetoria.duracao.toFixed(1)} s · ` +
          `erro ${(distancia(s.pos_W, sim.referenciaAtual.pos_W) * 100).toFixed(0)} cm`
        : '') +
      ` · mapa ${m.dims.nx}×${m.dims.ny}×${m.dims.nz} de ${m.resolucao} m, ${m.contarOcupadas()} blocos` +
      (ui.pausado ? ' · PAUSADO' : '');
  }
  requestAnimationFrame(quadroAnimacao);
}

cena.escalaVisual = ui.escalaVisual;
mudarCamera('livre');
mudarFerramenta('bloco');
carregarCenario(cenario);
requestAnimationFrame(quadroAnimacao);
