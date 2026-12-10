import { GANHOS_PADRAO, type GanhosCascata } from '../../control/cascata';
import { aplicarChao } from '../../physics/chao';
import { passoRK4 } from '../../physics/integradores';
import {
  CRAZYFLIE,
  G,
  derivada,
  deVetor,
  estadoInicial,
  forcaETorque,
  paraVetor,
  type EstadoPlanar,
} from '../../physics/planar';
import { DesenhoPlanar } from '../../render/planar2d';
import { Acumulador } from '../../sim/relogio';
import { SimuladorPlanar } from '../../sim/simuladorPlanar';
import {
  CORES,
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  el,
  fmt,
  grafico,
  montarInterativo,
  seletor,
  slider,
  Tela,
  t,
} from './util';

const RAD = Math.PI / 180;

function prepararDesenho(canvas: HTMLCanvasElement): DesenhoPlanar {
  const d = new DesenhoPlanar(canvas);
  d.redimensionar();
  new ResizeObserver(() => d.redimensionar()).observe(canvas);
  return d;
}

/**
 * Drone planar SEM controle: você é o controlador. Dois sliders mandam o
 * empuxo de cada rotor; a física é a do núcleo (forcaETorque + derivada + RK4).
 */
export function demoSemControle(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 340);
  const desenho = prepararDesenho(canvas);
  const p = CRAZYFLIE;
  const dt = 1 / 500;
  const acumulador = new Acumulador(dt);
  const hover = (p.massa * G) / 2;
  let s: EstadoPlanar = estadoInicial(0, 1);
  const rastro = { y: [] as number[], z: [] as number[] };
  const u = { fEsq: hover, fDir: hover };

  const reiniciar = () => {
    s = { ...estadoInicial(0, 1) };
    rastro.y.length = 0;
    rastro.z.length = 0;
  };
  const g = (v: number) => `${fmt(v * 1000, 1)} mN`;
  const sE = slider(controles, {
    rotulo: t('Rotor esquerdo', 'Left rotor'),
    min: 0,
    max: p.empuxoMaxRotor,
    passo: 0.0005,
    valor: u.fEsq,
    formato: g,
    aoMudar: (v) => (u.fEsq = v),
  });
  const sD = slider(controles, {
    rotulo: t('Rotor direito', 'Right rotor'),
    min: 0,
    max: p.empuxoMaxRotor,
    passo: 0.0005,
    valor: u.fDir,
    formato: g,
    aoMudar: (v) => (u.fDir = v),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Pairar (m·g/2 em cada)', 'Hover (m·g/2 each)'), () => {
    sE.valor = hover;
    sD.valor = hover;
    reiniciar();
  });
  botao(botoes, t('Subir', 'Climb'), () => {
    sE.valor = hover * 1.2;
    sD.valor = hover * 1.2;
  });
  botao(botoes, t('Reiniciar', 'Reset'), reiniciar);
  botaoQuebrar(botoes, t('Só 1% a mais na esquerda', 'Just 1% more on the left'), () => {
    reiniciar();
    sE.valor = hover * 1.01;
    sD.valor = hover;
  });

  animarQuandoVisivel(raiz, (decorrido) => {
    const n = acumulador.passos(decorrido);
    const { F, M } = forcaETorque(u, p);
    for (let i = 0; i < n; i++) {
      const x = passoRK4(paraVetor(s), (x) => derivada([...x], F, M, p), dt);
      s = aplicarChao(deVetor(x)).estado;
    }
    if (n > 0) {
      rastro.y.push(s.y);
      rastro.z.push(s.z);
      if (rastro.y.length > 600) {
        rastro.y.shift();
        rastro.z.shift();
      }
    }
    if (Math.abs(s.y) > 4 || s.z > 4) reiniciar();
    desenho.desenhar(s, { y: 0, z: 1 }, p, u.fEsq, u.fDir, rastro);
    const ay = (-F * Math.sin(s.phi)) / p.massa;
    const az = (F * Math.cos(s.phi)) / p.massa - G;
    saida.innerHTML = `
      <div>${t('Empuxo total F =', 'Total thrust F =')} ${fmt(F * 1000, 1)} mN ${t('(peso m·g =', '(weight m·g =')} ${fmt(p.massa * G * 1000, 1)} mN)</div>
      <div>${t('Momento M = braço·', 'Moment M = arm·')}(f<sub>${t('esq', 'left')}</sub> − f<sub>${t('dir', 'right')}</sub>) = ${fmt(M * 1e6, 1)} µN·m</div>
      <div>${t('Aceleração angular', 'Angular acceleration')} α = M/I = ${fmt(M / p.inercia, 0)} rad/s²</div>
      <div>φ = ${fmt(s.phi / RAD, 1)}°, ÿ = ${fmt(ay)} m/s², z̈ = ${fmt(az)} m/s²</div>`;
  });
}

/**
 * Drone planar COM a cascata do núcleo (SimuladorPlanar, a mesma da Fase 1).
 * Clique ou arraste na cena para mudar o alvo.
 */
export function demoCascata(raiz: HTMLElement): void {
  raiz.replaceChildren();
  const canvas = el('canvas', 'tela');
  canvas.style.height = '300px';
  const canvasG = el('canvas', 'tela');
  canvasG.style.height = '200px';
  const coluna = el('div', 'coluna');
  coluna.append(canvas, canvasG);
  const lado = el('div', 'lado');
  const controles = el('div', 'controles');
  const saida = el('div', 'saida');
  lado.append(controles, saida);
  raiz.append(coluna, lado);

  const desenho = prepararDesenho(canvas);
  const telaG = new Tela(canvasG);
  const sim = new SimuladorPlanar();
  sim.reiniciar(estadoInicial(0, 1));
  sim.referencia = { y: 1, z: 1.5 };
  const acumulador = new Acumulador(sim.dt);
  const rastro = { y: [] as number[], z: [] as number[] };
  const hist = {
    t: [] as number[],
    y: [] as number[],
    yRef: [] as number[],
    phi: [] as number[],
    phiRef: [] as number[],
  };

  const PRESETS: Record<string, GanhosCascata> = {
    padrao: GANHOS_PADRAO,
    kdBaixo: { ...GANHOS_PADRAO, y: { kp: 12, ki: 0, kd: 1.5 }, z: { kp: 16, ki: 0, kd: 1.5 } },
    anguloLento: { ...GANHOS_PADRAO, phi: { kp: 25, ki: 0, kd: 6 } },
    instavel: { ...GANHOS_PADRAO, phi: { kp: 40000, ki: 0, kd: 50 } },
  };
  const aplicar = (nome: string) => {
    const gs = PRESETS[nome] ?? GANHOS_PADRAO;
    Object.assign(sim.controle.pidY.ganhos, gs.y);
    Object.assign(sim.controle.pidZ.ganhos, gs.z);
    Object.assign(sim.controle.pidPhi.ganhos, gs.phi);
  };
  const reiniciar = () => {
    sim.reiniciar(estadoInicial(sim.estado.y, Math.max(sim.estado.z, 0.5)));
    rastro.y.length = 0;
    rastro.z.length = 0;
  };
  const sel = seletor(
    controles,
    t('Ganhos', 'Gains'),
    [
      ['padrao', t('Padrão do projeto', 'Project default')],
      ['kdBaixo', t('Pouco amortecimento (kd baixo)', 'Little damping (low kd)')],
      ['anguloLento', t('Laço interno lento', 'Slow inner loop')],
      ['instavel', t('Ganho de ângulo alto demais', 'Angle gain too high')],
    ] as const,
    'padrao',
    (v) => aplicar(v),
  );
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Degrau de 1,5 m', '1.5 m step'), () => {
    sim.referencia = { y: sim.referencia.y > 0 ? -1 : 1, z: 1.5 };
  });
  botao(botoes, t('Empurrão', 'Push'), () => sim.empurrar(0.12, 0, 0.1));
  botao(botoes, t('Reiniciar', 'Reset'), () => {
    sel.value = 'padrao';
    aplicar('padrao');
    sim.reiniciar(estadoInicial(0, 1));
    sim.referencia = { y: 1, z: 1.5 };
  });
  botaoQuebrar(botoes, t('Laço interno lento', 'Slow inner loop'), () => {
    sel.value = 'anguloLento';
    aplicar('anguloLento');
    sim.referencia = { y: sim.referencia.y > 0 ? -1 : 1, z: 1.5 };
  });

  let arrastando = false;
  const alvo = (ev: PointerEvent) => {
    const r = canvas.getBoundingClientRect();
    const ref = desenho.paraMundo(ev.clientX - r.left, ev.clientY - r.top);
    sim.referencia = {
      y: Math.max(-2.3, Math.min(2.3, ref.y)),
      z: Math.max(0.2, Math.min(2.4, ref.z)),
    };
  };
  canvas.addEventListener('pointerdown', (ev) => {
    arrastando = true;
    alvo(ev);
  });
  canvas.addEventListener('pointermove', (ev) => arrastando && alvo(ev));
  window.addEventListener('pointerup', () => (arrastando = false));

  animarQuandoVisivel(raiz, (decorrido) => {
    const n = acumulador.passos(decorrido);
    for (let i = 0; i < n; i++) {
      sim.passo();
      if (sim.passos % 10 === 0) {
        hist.t.push(sim.tempo);
        hist.y.push(sim.estado.y);
        hist.yRef.push(sim.referencia.y);
        hist.phi.push(sim.estado.phi / RAD);
        hist.phiRef.push(sim.controle.comandos.phiRef / RAD);
        if (hist.t.length > 400) for (const v of Object.values(hist)) v.shift();
      }
    }
    const e = sim.estado;
    if (!Number.isFinite(e.y + e.z + e.phi) || Math.abs(e.y) > 6 || e.z > 6) reiniciar();
    if (n > 0) {
      rastro.y.push(e.y);
      rastro.z.push(e.z);
      if (rastro.y.length > 500) {
        rastro.y.shift();
        rastro.z.shift();
      }
    }
    const c = sim.controle.comandos;
    desenho.desenhar(e, sim.referencia, sim.config.parametros, c.fEsq, c.fDir, rastro);
    telaG.limpar();
    const t0 = hist.t[0] ?? 0;
    const xMax = Math.max(t0 + 8, hist.t[hist.t.length - 1] ?? 0);
    const meio = telaG.largura / 2;
    grafico(
      telaG.ctx,
      { x: 0, y: 0, w: meio, h: telaG.altura },
      [
        {
          x: hist.t,
          y: hist.yRef,
          cor: CORES.verde,
          rotulo: t('y alvo', 'y target'),
          tracejada: true,
        },
        { x: hist.t, y: hist.y, cor: CORES.azul, rotulo: 'y' },
      ],
      { xMin: xMax - 8, xMax, yMin: -2.5, yMax: 2.5, rotuloY: t('posição (m)', 'position (m)') },
    );
    grafico(
      telaG.ctx,
      { x: meio, y: 0, w: meio, h: telaG.altura },
      [
        {
          x: hist.t,
          y: hist.phiRef,
          cor: CORES.verde,
          rotulo: t('φ pedido', 'φ commanded'),
          tracejada: true,
        },
        { x: hist.t, y: hist.phi, cor: CORES.amarelo, rotulo: 'φ' },
      ],
      { xMin: xMax - 8, xMax, yMin: -45, yMax: 45, rotuloY: t('ângulo (°)', 'angle (°)') },
    );
    const gy = sim.controle.pidY.ganhos;
    const gp = sim.controle.pidPhi.ganhos;
    saida.innerHTML = `
      <div>${t('Laço externo (posição):', 'Outer loop (position):')} kp = ${fmt(gy.kp, 0)}, kd = ${fmt(gy.kd, 1)} ${t('→ pede φ =', '→ asks for φ =')} ${fmt(c.phiRef / RAD, 1)}°</div>
      <div>${t('Laço interno (ângulo):', 'Inner loop (angle):')} kp = ${fmt(gp.kp, 0)}, kd = ${fmt(gp.kd, 0)} → M = ${fmt(c.M * 1e6, 1)} µN·m</div>
      <div>${t('Rotores: esq', 'Rotors: left')} ${fmt(c.fEsq * 1000, 1)} ${t('mN, dir', 'mN, right')} ${fmt(c.fDir * 1000, 1)} mN${c.mixerSaturado ? t(' <b class="aviso">(saturado)</b>', ' <b class="aviso">(saturated)</b>') : ''}</div>
      <div class="nota">${t('Clique ou arraste na cena para mover o alvo verde.', 'Click or drag in the scene to move the green target.')}</div>`;
  });
}
