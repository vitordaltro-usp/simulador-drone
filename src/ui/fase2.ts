import GUI from 'lil-gui';
import { GANHOS_3D_PADRAO, type GanhosCascata3D } from '../control/cascata3d';
import { paraEuler } from '../core/quat';
import { vec3 } from '../core/vec3';
import { CRAZYFLIE_3D, estadoInicialQuad } from '../physics/quadricoptero';
import { Cena3D, type NomeCamera } from '../render/cena3d';
import { Acumulador } from '../sim/relogio';
import {
  CANAIS_3D,
  FREQ_FISICA_3D,
  missaoQuadrado,
  Simulador3D,
  type Canal3D,
  type ModoVoo,
} from '../sim/simulador3d';
import { Telemetria } from '../sim/telemetria';
import { Entrada, focoEmCampoDeTexto } from './entrada';
import { GraficoTelemetria } from './graficos';
import '../estilo.css';

// Fase 2: quadricóptero 3D. Esta camada só liga as peças; o núcleo (física,
// controle, laço) está em src/physics, src/control e src/sim.

const RAD = Math.PI / 180;
const JANELA_S = 10;
const AMOSTRAS_POR_S = 100;
const DIVISOR_TELEMETRIA = FREQ_FISICA_3D / AMOSTRAS_POR_S;

const sim = new Simulador3D();
const acumulador = new Acumulador(sim.dt);
const telemetria = new Telemetria(CANAIS_3D, JANELA_S * AMOSTRAS_POR_S);
const entrada = new Entrada(window);

const areaCena = document.querySelector<HTMLElement>('#area-cena');
const areaGraficos = document.querySelector<HTMLElement>('#graficos');
const info = document.querySelector<HTMLElement>('#info');
if (!areaCena || !areaGraficos) throw new Error('Elementos da página não encontrados');
const cena = new Cena3D(areaCena);

// ------------------------------------------------------------------ estado da UI
const MODOS: Record<string, ModoVoo> = {
  'Posição (autônomo)': 'posicao',
  'Ângulo (manual)': 'angulo',
  'Acro (manual)': 'acro',
  Desarmado: 'desarmado',
};
const CAMERAS: Record<string, NomeCamera> = { Seguir: 'seguir', Livre: 'livre', FPV: 'fpv' };

const ui = {
  pausado: false,
  velocidade: 1,
  integrador: sim.config.integrador,
  modo: sim.modo,
  camera: cena.camera,
  escalaVisual: 2,
  cargaExtra: 0,
  tauMotor_ms: CRAZYFLIE_3D.tauMotor * 1000,
  ventoX: 0,
  ventoY: 0,
  alvoX: 0,
  alvoY: 0,
  alvoZ: 1,
  alvoPsi_graus: 0,
  missaoAtiva: false,
  preset: 'Padrão',
  inclinacaoMax: sim.controle.limites.inclinacaoMax / RAD,
};

// ------------------------------------------------------------------------ ações
function reiniciar(): void {
  sim.reiniciar(estadoInicialQuad());
  acumulador.reiniciar();
  telemetria.limpar();
  cena.limparRastro();
}

function empurrar(): void {
  // ~1 peso de lado durante 0,15 s, na direção do "y" do corpo projetado no chão
  const psi = paraEuler(sim.estado.q_WB).psi;
  const f = sim.config.parametros.massa * 9.81;
  sim.empurrar(vec3(-Math.sin(psi) * f, Math.cos(psi) * f, 0), 0.15);
}

function aplicarAlvo(): void {
  sim.alvo = {
    pos_W: vec3(ui.alvoX, ui.alvoY, Math.max(0, ui.alvoZ)),
    psi: ui.alvoPsi_graus * RAD,
  };
}

function alternarMissao(ativa: boolean): void {
  ui.missaoAtiva = ativa;
  const pontos = ativa ? missaoQuadrado(2, Math.max(0.3, ui.alvoZ)) : null;
  sim.definirMissao(pontos);
  cena.definirWaypoints(pontos ? pontos.map((p) => p.pos_W) : []);
  if (ativa) mudarModo('posicao');
}

function mudarModo(modo: ModoVoo): void {
  ui.modo = modo;
  sim.mudarModo(modo);
  if (modo === 'posicao' && !sim.missao) {
    // continua parado onde está
    const p = sim.alvo.pos_W;
    Object.assign(ui, {
      alvoX: p.x,
      alvoY: p.y,
      alvoZ: Math.max(p.z, 0.5),
      alvoPsi_graus: sim.alvo.psi / RAD,
    });
    aplicarAlvo();
  }
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

function mudarCamera(nome: NomeCamera): void {
  ui.camera = nome;
  cena.camera = nome;
  if (nome === 'livre') cena.centralizarOrbita(sim.estado.pos_W);
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

// ---------------------------------------------------------------------- painel
const gui = new GUI({
  title: 'Fase 2: quadricóptero 3D',
  container: document.querySelector('#gui')!,
});

const pastaVoo = gui.addFolder('Voo');
pastaVoo.add(ui, 'modo', MODOS).name('modo (1–4)').onChange(mudarModo).listen();
pastaVoo.add(ui, 'camera', CAMERAS).name('câmera (C)').onChange(mudarCamera).listen();
pastaVoo.add(ui, 'missaoAtiva').name('missão: quadrado 2 m').onChange(alternarMissao).listen();
const pastaAlvo = pastaVoo.addFolder('Alvo (modo posição)');
pastaAlvo.add(ui, 'alvoX', -10, 10, 0.1).name('x leste (m)').onChange(aplicarAlvo).listen();
pastaAlvo.add(ui, 'alvoY', -10, 10, 0.1).name('y norte (m)').onChange(aplicarAlvo).listen();
pastaAlvo.add(ui, 'alvoZ', 0, 10, 0.1).name('z altura (m)').onChange(aplicarAlvo).listen();
pastaAlvo
  .add(ui, 'alvoPsi_graus', -180, 180, 5)
  .name('guinada ψ (°)')
  .onChange(aplicarAlvo)
  .listen();

const pastaSim = gui.addFolder('Simulação');
pastaSim.add(ui, 'pausado').name('pausar (espaço)').listen();
pastaSim.add(ui, 'velocidade', [0.1, 0.25, 0.5, 1, 2]).name('velocidade');
pastaSim
  .add(ui, 'integrador', { RK4: 'rk4', 'Euler semi-implícito': 'euler-semi-implicito' })
  .name('integrador')
  .onChange((v: typeof sim.config.integrador) => (sim.config.integrador = v));
pastaSim.add({ reiniciar }, 'reiniciar').name('reiniciar (R)');
pastaSim.add({ empurrar }, 'empurrar').name('empurrão lateral (E)');
pastaSim
  .add(ui, 'escalaVisual', 1, 8, 0.5)
  .name('drone desenhado N× maior')
  .onChange((v: number) => (cena.escalaVisual = v));

const pastaDrone = gui.addFolder('Drone e ambiente');
pastaDrone
  .add(ui, 'cargaExtra', -20, 60, 1)
  .name('carga extra (%)')
  .onChange((v: number) => (sim.config.parametros.massa = CRAZYFLIE_3D.massa * (1 + v / 100)));
pastaDrone
  .add(ui, 'tauMotor_ms', 5, 100, 1)
  .name('atraso do motor τ (ms)')
  .onChange((v: number) => (sim.config.parametros.tauMotor = v / 1000));
const atualizarVento = () => (sim.vento_W = vec3(ui.ventoX, ui.ventoY, 0));
pastaDrone.add(ui, 'ventoX', -5, 5, 0.1).name('vento leste (m/s)').onChange(atualizarVento);
pastaDrone.add(ui, 'ventoY', -5, 5, 0.1).name('vento norte (m/s)').onChange(atualizarVento);

// ----- ganhos
const PRESETS: Record<string, GanhosCascata3D> = {
  Padrão: GANHOS_3D_PADRAO,
  'Sem integrador (teste com carga extra)': {
    ...GANHOS_3D_PADRAO,
    velocidade: {
      x: { kp: 3, ki: 0, kd: 0 },
      y: { kp: 3, ki: 0, kd: 0 },
      z: { kp: 4, ki: 0, kd: 0 },
    },
  },
  'Taxa sem D (menos amortecida)': {
    ...GANHOS_3D_PADRAO,
    taxa: { ...GANHOS_3D_PADRAO.taxa, x: { kp: 40, ki: 0, kd: 0 }, y: { kp: 40, ki: 0, kd: 0 } },
  },
  'Taxa instável (kp alto, sem D)': {
    ...GANHOS_3D_PADRAO,
    taxa: {
      ...GANHOS_3D_PADRAO.taxa,
      x: { kp: 1000, ki: 0, kd: 0 },
      y: { kp: 1000, ki: 0, kd: 0 },
    },
  },
  'Atitude lenta (cascata sem separação)': {
    ...GANHOS_3D_PADRAO,
    atitude: vec3(1.5, 1.5, 1),
  },
};

const pastaGanhos = gui.addFolder('Ganhos');
pastaGanhos.close();
pastaGanhos.add(ui, 'preset', Object.keys(PRESETS)).name('preset').onChange(aplicarPreset);
pastaGanhos
  .add(ui, 'inclinacaoMax', 5, 80, 1)
  .name('inclinação máx. (°)')
  .onChange((v: number) => (sim.controle.limites.inclinacaoMax = v * RAD));

const ctrl = sim.controle;
const ganhosUI = {
  posXY: ctrl.ganhosPosicao.x,
  posZ: ctrl.ganhosPosicao.z,
  atRP: ctrl.ganhosAtitude.x,
  atYaw: ctrl.ganhosAtitude.z,
};
const fPos = pastaGanhos.addFolder('posição → velocidade (1/s)');
fPos.add(ganhosUI, 'posXY', 0, 5, 0.05).name('kp x, y').onChange(atualizarGanhosVetoriais);
fPos.add(ganhosUI, 'posZ', 0, 5, 0.05).name('kp z').onChange(atualizarGanhosVetoriais);
const fVel = pastaGanhos.addFolder('velocidade → aceleração');
for (const [i, eixo] of ['x', 'y', 'z'].entries()) {
  const g = ctrl.pidVel[i]!.ganhos;
  fVel.add(g, 'kp', 0, 15, 0.1).name(`kp ${eixo}`);
  fVel.add(g, 'ki', 0, 10, 0.1).name(`ki ${eixo}`);
}
const fAt = pastaGanhos.addFolder('atitude → taxa (1/s)');
fAt.add(ganhosUI, 'atRP', 0, 30, 0.5).name('kp rolagem/arfagem').onChange(atualizarGanhosVetoriais);
fAt.add(ganhosUI, 'atYaw', 0, 15, 0.5).name('kp guinada').onChange(atualizarGanhosVetoriais);
const fTaxa = pastaGanhos.addFolder('taxa → aceleração angular');
for (const [i, eixo] of ['p (rolagem)', 'q (arfagem)', 'r (guinada)'].entries()) {
  const g = ctrl.pidTaxa[i]!.ganhos;
  fTaxa.add(g, 'kp', 0, 1500, 1).name(`kp ${eixo}`);
  fTaxa.add(g, 'ki', 0, 200, 1).name(`ki ${eixo}`);
  fTaxa.add(g, 'kd', 0, 5, 0.05).name(`kd ${eixo}`);
}

function atualizarGanhosVetoriais(): void {
  ctrl.ganhosPosicao = vec3(ganhosUI.posXY, ganhosUI.posXY, ganhosUI.posZ);
  ctrl.ganhosAtitude = vec3(ganhosUI.atRP, ganhosUI.atRP, ganhosUI.atYaw);
}

function aplicarPreset(nome: string): void {
  const g = PRESETS[nome] ?? GANHOS_3D_PADRAO;
  Object.assign(ganhosUI, {
    posXY: g.posicao.x,
    posZ: g.posicao.z,
    atRP: g.atitude.x,
    atYaw: g.atitude.z,
  });
  atualizarGanhosVetoriais();
  [g.velocidade.x, g.velocidade.y, g.velocidade.z].forEach((k, i) =>
    Object.assign(ctrl.pidVel[i]!.ganhos, k),
  );
  [g.taxa.x, g.taxa.y, g.taxa.z].forEach((k, i) => Object.assign(ctrl.pidTaxa[i]!.ganhos, k));
  gui.controllersRecursive().forEach((c) => c.updateDisplay());
}

const pastaManual = gui.addFolder('Pilotagem manual');
pastaManual.close();
const manualUI = {
  anguloMax: sim.config.manual.anguloMax / RAD,
  taxaRP: sim.config.manual.taxasAcro.x / RAD,
  taxaYaw: sim.config.manual.taxasAcro.z / RAD,
};
const atualizarManual = () => {
  sim.config.manual.anguloMax = manualUI.anguloMax * RAD;
  sim.config.manual.taxasAcro = vec3(
    manualUI.taxaRP * RAD,
    manualUI.taxaRP * RAD,
    manualUI.taxaYaw * RAD,
  );
};
pastaManual.add(manualUI, 'anguloMax', 5, 60, 1).name('ângulo máx. (°)').onChange(atualizarManual);
pastaManual
  .add(manualUI, 'taxaRP', 90, 1000, 10)
  .name('acro: rolagem/arfagem (°/s)')
  .onChange(atualizarManual);
pastaManual
  .add(manualUI, 'taxaYaw', 90, 800, 10)
  .name('acro: guinada (°/s)')
  .onChange(atualizarManual);
pastaManual.add(sim.config.manual, 'expo', 0, 1, 0.05).name('acro: expo');

// ------------------------------------------------------------------- teclado
// Menus e caixas de seleção do painel soltam o foco depois de mudar; senão as
// setas mudariam a opção do menu em vez de pilotar.
document.querySelector('#gui')!.addEventListener('change', (ev) => {
  const alvo = ev.target;
  if (alvo instanceof HTMLSelectElement || alvo instanceof HTMLInputElement) {
    if (!focoEmCampoDeTexto(alvo)) alvo.blur();
  }
});
const ATALHOS_MODO: Record<string, ModoVoo> = {
  Digit1: 'posicao',
  Digit2: 'angulo',
  Digit3: 'acro',
  Digit4: 'desarmado',
};
const ORDEM_CAMERAS: NomeCamera[] = ['seguir', 'livre', 'fpv'];

window.addEventListener('keydown', (ev) => {
  if (focoEmCampoDeTexto(ev.target) || Entrada.eTeclaDeVoo(ev.code)) return;
  const modo = ATALHOS_MODO[ev.code];
  if (modo) mudarModo(modo);
  else if (ev.code === 'Space') {
    ui.pausado = !ui.pausado;
    ev.preventDefault();
  } else if (ev.code === 'KeyR') reiniciar();
  else if (ev.code === 'KeyE') empurrar();
  else if (ev.code === 'KeyC') {
    const i = ORDEM_CAMERAS.indexOf(ui.camera);
    mudarCamera(ORDEM_CAMERAS[(i + 1) % ORDEM_CAMERAS.length] ?? 'seguir');
  }
});

// Clique (sem arrastar) no chão: move o alvo para lá, mantendo a altura,
// e vira o nariz para ele.
const DIST_MIN_VIRAR = 0.3; // m
let inicioClique: { x: number; y: number } | null = null;
cena.renderer.domElement.addEventListener(
  'pointerdown',
  (ev) => (inicioClique = { x: ev.clientX, y: ev.clientY }),
);
cena.renderer.domElement.addEventListener('pointerup', (ev) => {
  if (!inicioClique || Math.hypot(ev.clientX - inicioClique.x, ev.clientY - inicioClique.y) > 4)
    return;
  const p = cena.pontoNoChao(ev.clientX, ev.clientY);
  if (!p) return;
  if (ui.missaoAtiva) alternarMissao(false);
  // Troca de modo ANTES de definir o alvo: mudarModo põe o alvo onde o drone está.
  if (ui.modo !== 'posicao') mudarModo('posicao');
  // Vira o nariz para o ponto clicado, como o PX4 faz em missões
  // (MPC_YAW_MODE = 0). Se o ponto está muito perto, mantém o rumo: a direção
  // até ele é quase aleatória e o drone giraria à toa.
  const d = sim.estado.pos_W;
  const [dx, dy] = [p.x - d.x, p.y - d.y];
  const psi = Math.hypot(dx, dy) > DIST_MIN_VIRAR ? Math.atan2(dy, dx) : ui.alvoPsi_graus * RAD;
  Object.assign(ui, { alvoX: p.x, alvoY: p.y, alvoPsi_graus: psi / RAD });
  aplicarAlvo();
});

// ------------------------------------------------------------------- gráficos
interface DefGrafico {
  g: GraficoTelemetria;
  canais: readonly Canal3D[];
  fator: number;
}
const COR = { x: '#e5484d', y: '#30a46c', z: '#3e63dd' };
const graficos: DefGrafico[] = [
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Posição',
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
        titulo: 'Atitude (Euler Z-Y-X)',
        unidade: 'graus',
        series: [
          { rotulo: 'φ', cor: COR.x },
          { rotulo: 'θ', cor: COR.y },
          { rotulo: 'ψ', cor: COR.z },
          { rotulo: 'φ ref', cor: COR.x, tracejado: true },
          { rotulo: 'θ ref', cor: COR.y, tracejado: true },
          { rotulo: 'ψ ref', cor: COR.z, tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['phi', 'theta', 'psi', 'phiRef', 'thetaRef', 'psiRef'],
    fator: 1 / RAD,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Taxa angular no corpo',
        unidade: '°/s',
        series: [
          { rotulo: 'p', cor: COR.x },
          { rotulo: 'q', cor: COR.y },
          { rotulo: 'r', cor: COR.z },
          { rotulo: 'p ref', cor: COR.x, tracejado: true },
          { rotulo: 'q ref', cor: COR.y, tracejado: true },
          { rotulo: 'r ref', cor: COR.z, tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['p', 'q', 'r', 'pRef', 'qRef', 'rRef'],
    fator: 1 / RAD,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Empuxo dos motores',
        unidade: 'N',
        series: [
          { rotulo: 'M1 FD', cor: '#00a2c7' },
          { rotulo: 'M2 TE', cor: '#3e63dd' },
          { rotulo: 'M3 FE', cor: '#ffb224' },
          { rotulo: 'M4 TD', cor: '#e5484d' },
          { rotulo: 'máximo', cor: '#8b949e', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['f1', 'f2', 'f3', 'f4', 'fMax'],
    fator: 1,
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

// --------------------------------------------------------------- laço principal
const NOMES_MODO: Record<ModoVoo, string> = {
  posicao: 'POSIÇÃO',
  angulo: 'ÂNGULO',
  acro: 'ACRO',
  desarmado: 'DESARMADO',
};
let anterior = performance.now();
let quadro = 0;

function quadroAnimacao(agora: number): void {
  const decorrido = Math.min((agora - anterior) / 1000, 0.1);
  anterior = agora;
  sim.manches = entrada.atualizar(decorrido);

  if (!ui.pausado) {
    const n = acumulador.passos(decorrido * ui.velocidade);
    for (let i = 0; i < n; i++) {
      sim.passo();
      if (sim.passos % DIVISOR_TELEMETRIA === 0) telemetria.registrar(sim.amostra());
    }
  }

  const s = sim.estado;
  const alvo = sim.modo === 'posicao' ? sim.referenciaAtual.pos_W : null;
  cena.desenhar(
    s.pos_W,
    s.q_WB,
    alvo,
    s.motores,
    ui.pausado ? 0 : decorrido,
    !ui.pausado && quadro % 2 === 0,
  );
  if (quadro++ % 2 === 0) atualizarGraficos();

  if (info) {
    const e = paraEuler(s.q_WB);
    const v = Math.hypot(s.vel_W.x, s.vel_W.y, s.vel_W.z);
    info.textContent =
      `${NOMES_MODO[sim.modo]} · t = ${sim.tempo.toFixed(1)} s · ` +
      `pos = (${s.pos_W.x.toFixed(2)}, ${s.pos_W.y.toFixed(2)}, ${s.pos_W.z.toFixed(2)}) m · ` +
      `|v| = ${v.toFixed(2)} m/s · φ ${(e.phi / RAD).toFixed(0)}° θ ${(e.theta / RAD).toFixed(0)}° ψ ${(e.psi / RAD).toFixed(0)}°` +
      (sim.missao && sim.modo === 'posicao'
        ? ` · waypoint ${sim.missao.indice + 1}/${sim.missao.pontos.length}`
        : '') +
      (sim.controle.comandos.mixerSaturado ? ' · MOTORES SATURADOS' : '') +
      (entrada.gamepadConectado ? ' · 🎮' : '') +
      (ui.pausado ? ' · PAUSADO' : '');
  }
  requestAnimationFrame(quadroAnimacao);
}

aplicarAlvo();
requestAnimationFrame(quadroAnimacao);
