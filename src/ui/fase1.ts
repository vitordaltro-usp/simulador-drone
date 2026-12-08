import GUI from 'lil-gui';
import { GANHOS_PADRAO, type GanhosCascata } from '../control/cascata';
import { CRAZYFLIE, estadoInicial } from '../physics/planar';
import { DesenhoPlanar } from '../render/planar2d';
import { Acumulador } from '../sim/relogio';
import { CANAIS, FREQ_FISICA, SimuladorPlanar } from '../sim/simuladorPlanar';
import { Telemetria } from '../sim/telemetria';
import { GraficoTelemetria } from './graficos';
import '../estilo.css';

// Fase 1: quadricóptero planar seguindo o mouse.
// Esta camada só liga as peças: o núcleo (física, controle, laço) está em
// src/physics, src/control e src/sim e não sabe que existe navegador.

const RAD = Math.PI / 180;
const JANELA_S = 10; // segundos de telemetria visíveis
const AMOSTRAS_POR_S = 100;
const DIVISOR_TELEMETRIA = FREQ_FISICA / AMOSTRAS_POR_S;

const sim = new SimuladorPlanar();
const acumulador = new Acumulador(sim.dt);
const telemetria = new Telemetria(CANAIS, JANELA_S * AMOSTRAS_POR_S);

const canvas = document.querySelector<HTMLCanvasElement>('#cena');
const areaGraficos = document.querySelector<HTMLElement>('#graficos');
if (!canvas || !areaGraficos) throw new Error('Elementos da página não encontrados');
const desenho = new DesenhoPlanar(canvas);

// ---------------------------------------------------------------- parâmetros
const estado = {
  pausado: false,
  velocidade: 1,
  seguirMouse: true,
  integrador: sim.config.integrador,
  antiWindup: true,
  cargaExtra: 0, // % da massa nominal, só no drone real
  inclinacaoMax: sim.controle.limites.inclinacaoMax / RAD,
  preset: 'Padrão',
};

const PRESETS: Record<string, GanhosCascata> = {
  Padrão: GANHOS_PADRAO,
  'Com integrador (corrige carga extra)': {
    ...GANHOS_PADRAO,
    z: { kp: 16, ki: 6, kd: 8 },
    y: { kp: 12, ki: 3, kd: 7 },
  },
  'Pouco amortecimento (kd baixo)': {
    ...GANHOS_PADRAO,
    y: { kp: 12, ki: 0, kd: 1 },
    z: { kp: 16, ki: 0, kd: 1 },
  },
  'Ângulo lento (cascata sem separação)': {
    ...GANHOS_PADRAO,
    phi: { kp: 25, ki: 0, kd: 6 },
  },
  'Instável (ganho de ângulo alto demais)': {
    ...GANHOS_PADRAO,
    phi: { kp: 40000, ki: 0, kd: 50 },
  },
  'Integrador agressivo (windup)': {
    ...GANHOS_PADRAO,
    y: { kp: 12, ki: 25, kd: 7 },
    z: { kp: 16, ki: 25, kd: 8 },
  },
};

const gui = new GUI({ title: 'Fase 1: drone planar', container: document.querySelector('#gui')! });

const pastaSim = gui.addFolder('Simulação');
pastaSim.add(estado, 'pausado').name('pausar (espaço)').listen();
pastaSim.add(estado, 'velocidade', [0.1, 0.25, 0.5, 1, 2]).name('velocidade');
pastaSim
  .add(estado, 'integrador', { RK4: 'rk4', 'Euler semi-implícito': 'euler-semi-implicito' })
  .name('integrador')
  .onChange((v: typeof sim.config.integrador) => (sim.config.integrador = v));
pastaSim.add(estado, 'seguirMouse').name('seguir o mouse');
pastaSim.add({ reiniciar }, 'reiniciar').name('reiniciar (R)');
pastaSim.add({ empurrar }, 'empurrar').name('empurrão lateral (E)');

const pastaDrone = gui.addFolder('Drone');
pastaDrone
  .add(estado, 'cargaExtra', -30, 60, 1)
  .name('carga extra (%)')
  .onChange((v: number) => {
    // Só o drone real fica mais pesado; o controlador continua com a massa nominal.
    sim.config.parametros.massa = CRAZYFLIE.massa * (1 + v / 100);
  });
pastaDrone
  .add(sim.config.parametros, 'empuxoMaxRotor', 0.15, 0.6, 0.01)
  .name('empuxo máx. por rotor (N)')
  .onChange((v: number) => (sim.config.parametrosControle.empuxoMaxRotor = v));

const pastaGanhos = gui.addFolder('Ganhos');
pastaGanhos
  .add(estado, 'preset', Object.keys(PRESETS))
  .name('preset')
  .onChange((nome: string) => aplicarPreset(nome));
const controlesGanhos: ReturnType<GUI['add']>[] = [];
function pastaPID(
  titulo: string,
  pid: { ganhos: { kp: number; ki: number; kd: number } },
  max: [number, number, number],
) {
  const f = pastaGanhos.addFolder(titulo);
  controlesGanhos.push(
    f.add(pid.ganhos, 'kp', 0, max[0]).name('kp'),
    f.add(pid.ganhos, 'ki', 0, max[1]).name('ki'),
    f.add(pid.ganhos, 'kd', 0, max[2]).name('kd'),
  );
}
pastaPID('posição y (saída em m/s²)', sim.controle.pidY, [60, 30, 25]);
pastaPID('posição z (saída em m/s²)', sim.controle.pidZ, [60, 30, 25]);
pastaPID('ângulo φ (saída em rad/s²)', sim.controle.pidPhi, [50000, 2000, 200]);
pastaGanhos
  .add(estado, 'antiWindup')
  .name('anti-windup')
  .onChange((v: boolean) => (sim.controle.antiWindup = v));
pastaGanhos
  .add(estado, 'inclinacaoMax', 5, 80, 1)
  .name('inclinação máx. (°)')
  .onChange((v: number) => (sim.controle.limites.inclinacaoMax = v * RAD));

function aplicarPreset(nome: string): void {
  const g = PRESETS[nome] ?? GANHOS_PADRAO;
  Object.assign(sim.controle.pidY.ganhos, g.y);
  Object.assign(sim.controle.pidZ.ganhos, g.z);
  Object.assign(sim.controle.pidPhi.ganhos, g.phi);
  for (const c of controlesGanhos) c.updateDisplay();
}

// ------------------------------------------------------------------ ações
function reiniciar(): void {
  const ref = sim.referencia;
  sim.reiniciar(estadoInicial(0, 0));
  sim.referencia = ref;
  acumulador.reiniciar();
  telemetria.limpar();
}

function empurrar(): void {
  // Força lateral de ~1 peso durante 0,15 s.
  sim.empurrar(sim.config.parametros.massa * 9.81, 0, 0.15);
}

function moverAlvo(ev: PointerEvent, forcar: boolean): void {
  if (!estado.seguirMouse && !forcar) return;
  const r = canvas!.getBoundingClientRect();
  const alvo = desenho.paraMundo(ev.clientX - r.left, ev.clientY - r.top);
  sim.referencia = {
    y: Math.min(Math.max(alvo.y, desenho.faixaY[0]), desenho.faixaY[1]),
    z: Math.min(Math.max(alvo.z, 0), desenho.faixaZ[1]),
  };
}
canvas.addEventListener('pointermove', (ev) => moverAlvo(ev, false));
canvas.addEventListener('pointerdown', (ev) => moverAlvo(ev, true));

window.addEventListener('keydown', (ev) => {
  if (ev.target instanceof HTMLInputElement) return;
  if (ev.code === 'Space') {
    estado.pausado = !estado.pausado;
    ev.preventDefault();
  } else if (ev.code === 'KeyR') reiniciar();
  else if (ev.code === 'KeyE') empurrar();
});

// --------------------------------------------------------------- gráficos
const graficos = [
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Posição y',
        unidade: 'm',
        series: [
          { rotulo: 'y', cor: '#00a2c7' },
          { rotulo: 'y ref', cor: '#30a46c', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['y', 'yRef'] as const,
    fator: 1,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Altura z',
        unidade: 'm',
        series: [
          { rotulo: 'z', cor: '#00a2c7' },
          { rotulo: 'z ref', cor: '#30a46c', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['z', 'zRef'] as const,
    fator: 1,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Rolagem φ',
        unidade: 'graus',
        series: [
          { rotulo: 'φ', cor: '#00a2c7' },
          { rotulo: 'φ ref', cor: '#30a46c', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['phi', 'phiRef'] as const,
    fator: 1 / RAD,
  },
  {
    g: new GraficoTelemetria(
      {
        titulo: 'Empuxo dos rotores',
        unidade: 'N',
        series: [
          { rotulo: 'esquerdo (+y_B)', cor: '#ffb224' },
          { rotulo: 'direito (−y_B)', cor: '#e5484d' },
          { rotulo: 'máximo', cor: '#8b949e', tracejado: true },
        ],
      },
      areaGraficos,
    ),
    canais: ['fEsq', 'fDir', 'fMax'] as const,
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
  desenho.redimensionar();
  // clientWidth inclui o padding de 8 px de cada lado.
  for (const { g } of graficos) g.redimensionar(areaGraficos!.clientWidth - 16);
}
window.addEventListener('resize', redimensionar);
redimensionar();

// ------------------------------------------------------------- laço principal
const info = document.querySelector<HTMLElement>('#info');
let anterior = performance.now();
let quadro = 0;

function quadroAnimacao(agora: number): void {
  const decorrido = (agora - anterior) / 1000;
  anterior = agora;

  if (!estado.pausado) {
    const n = acumulador.passos(decorrido * estado.velocidade);
    for (let i = 0; i < n; i++) {
      sim.passo();
      if (sim.passos % DIVISOR_TELEMETRIA === 0) telemetria.registrar(sim.amostra());
    }
  }

  const c = sim.controle.comandos;
  desenho.desenhar(sim.estado, sim.referencia, sim.config.parametros, c.fEsq, c.fDir, {
    y: telemetria.serie('y'),
    z: telemetria.serie('z'),
  });
  if (quadro++ % 2 === 0) atualizarGraficos();

  if (info) {
    const s = sim.estado;
    info.textContent =
      `t = ${sim.tempo.toFixed(1)} s · y = ${s.y.toFixed(2)} m · z = ${s.z.toFixed(2)} m · ` +
      `φ = ${(s.phi / RAD).toFixed(1)}°` +
      (c.mixerSaturado ? ' · MOTORES SATURADOS' : '') +
      (estado.pausado ? ' · PAUSADO' : '');
  }
  requestAnimationFrame(quadroAnimacao);
}
requestAnimationFrame(quadroAnimacao);
