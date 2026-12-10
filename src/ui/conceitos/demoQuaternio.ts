import {
  AmbientLight,
  ArrowHelper,
  AxesHelper,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  PerspectiveCamera,
  Scene,
  Vector3,
  WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { deEixoAngulo, deEuler, girar, mul, normaQ, paraEuler, type Quat } from '../../core/quat';
import { EX, EZ, vec3 } from '../../core/vec3';
import { criarDroneVisual } from '../../render/modeloDrone';
import { ROTACAO_ENU_PARA_THREE } from '../../render/enuParaThree';
import {
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  el,
  fmt,
  seletor,
  slider,
  type Slider,
  t,
} from './util';

/**
 * Quatérnio girando o drone. O quatérnio é calculado pelo núcleo
 * (src/core/quat.ts) e o Three.js só desenha: dentro do grupo-raiz em ENU,
 * a orientação do drone é exatamente q_WB.
 */
export function demoQuaternio(raiz: HTMLElement): void {
  raiz.replaceChildren();
  const area = el('div', 'tela tela3d');
  const lado = el('div', 'lado');
  const controles = el('div', 'controles');
  const saida = el('div', 'saida');
  lado.append(controles, saida);
  raiz.append(area, lado);

  // ---------------------------------------------------------------- cena
  const cena = new Scene();
  cena.background = new Color('#11151c');
  const camera = new PerspectiveCamera(40, 1, 0.01, 50);
  camera.position.set(1.6, 1.2, 1.9);
  const renderer = new WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  area.append(renderer.domElement);
  const orbita = new OrbitControls(camera, renderer.domElement);
  orbita.enableDamping = true;
  cena.add(new AmbientLight(0xffffff, 0.7));
  const luz = new DirectionalLight(0xffffff, 1.6);
  luz.position.set(2, 4, 3);
  cena.add(luz);
  cena.add(new GridHelper(3, 12, 0x2a313a, 0x1f252d));

  // Tudo abaixo de `enu` é descrito em ENU (x leste, y norte, z cima).
  const enu = new Group();
  enu.quaternion.set(...ROTACAO_ENU_PARA_THREE);
  cena.add(enu);
  const eixosMundo = new AxesHelper(0.9);
  enu.add(eixosMundo);

  const drone = criarDroneVisual();
  const corpo = new Group();
  drone.raiz.scale.setScalar(4.5);
  corpo.add(drone.raiz);
  corpo.add(new AxesHelper(0.55)); // eixos do corpo (FLU)
  enu.add(corpo);

  const setaEixo = new ArrowHelper(
    new Vector3(0, 0, 1),
    new Vector3(0, 0, 0),
    1,
    0xffb224,
    0.08,
    0.05,
  );
  enu.add(setaEixo);

  const redimensionar = () => {
    const w = area.clientWidth;
    const h = area.clientHeight;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  new ResizeObserver(redimensionar).observe(area);
  redimensionar();

  // ------------------------------------------------------------ estado
  type Modo = 'eixo' | 'euler';
  const est = { modo: 'eixo' as Modo, az: 30, el: 50, ang: 60, phi: 0, theta: 0, psi: 0, sinal: 1 };
  let q: Quat = deEixoAngulo(EZ, 0);
  let nota = '';

  const eixoAtual = () => {
    const a = (est.az * Math.PI) / 180;
    const e = (est.el * Math.PI) / 180;
    return vec3(Math.cos(e) * Math.cos(a), Math.cos(e) * Math.sin(a), Math.sin(e));
  };

  const recalcular = () => {
    if (est.modo === 'eixo') {
      q = deEixoAngulo(eixoAtual(), (est.ang * Math.PI) / 180);
    } else {
      const r = Math.PI / 180;
      q = deEuler({ phi: est.phi * r, theta: est.theta * r, psi: est.psi * r });
    }
    if (est.sinal < 0) q = { w: -q.w, x: -q.x, y: -q.y, z: -q.z };
    mostrar();
  };

  const mostrar = () => {
    corpo.quaternion.set(q.x, q.y, q.z, q.w);
    const eixo = eixoAtual();
    setaEixo.visible = est.modo === 'eixo';
    setaEixo.setDirection(new Vector3(eixo.x, eixo.y, eixo.z));
    const e = paraEuler(q);
    const frente = girar(q, EX);
    const g = (v: number) => fmt((v * 180) / Math.PI, 1) + '°';
    saida.innerHTML = `
      <div class="eq">q = (<b>${fmt(q.w, 3)}</b>, ${fmt(q.x, 3)}, ${fmt(q.y, 3)}, ${fmt(q.z, 3)})</div>
      <div>|q| = ${fmt(normaQ(q), 4)} ${t('(sempre 1: é um quatérnio unitário)', '(always 1: it is a unit quaternion)')}</div>
      <div>w = cos(θ/2), (x, y, z) = ${t('sen(θ/2)·eixo', 'sin(θ/2)·axis')}</div>
      <div>Euler Z-Y-X: φ = ${g(e.phi)}, θ = ${g(e.theta)}, ψ = ${g(e.psi)}</div>
      <div>${t('Frente do drone (x do corpo) no mundo:', 'Drone front (body x) in the world:')} (${fmt(frente.x)}, ${fmt(frente.y)}, ${fmt(frente.z)})</div>
      ${nota ? `<div class="aviso">${nota}</div>` : ''}`;
  };

  // --------------------------------------------------------- controles
  const grupoEixo = el('div');
  const grupoEuler = el('div');
  const deg = (v: number) => `${v.toFixed(0)}°`;
  seletor(
    controles,
    t('Modo', 'Mode'),
    [
      ['eixo', t('Eixo + ângulo', 'Axis + angle')],
      ['euler', t('Ângulos de Euler', 'Euler angles')],
    ] as const,
    'eixo',
    (m) => {
      est.modo = m;
      grupoEixo.hidden = m !== 'eixo';
      grupoEuler.hidden = m !== 'euler';
      nota = '';
      recalcular();
    },
  );
  controles.append(grupoEixo, grupoEuler);
  grupoEuler.hidden = true;
  const mudar = (campo: 'az' | 'el' | 'ang' | 'phi' | 'theta' | 'psi') => (v: number) => {
    est[campo] = v;
    recalcular();
  };
  slider(grupoEixo, {
    rotulo: t('Eixo: azimute', 'Axis: azimuth'),
    min: -180,
    max: 180,
    passo: 1,
    valor: est.az,
    formato: deg,
    aoMudar: mudar('az'),
  });
  slider(grupoEixo, {
    rotulo: t('Eixo: elevação', 'Axis: elevation'),
    min: -90,
    max: 90,
    passo: 1,
    valor: est.el,
    formato: deg,
    aoMudar: mudar('el'),
  });
  const sAng = slider(grupoEixo, {
    rotulo: t('Ângulo θ', 'Angle θ'),
    min: -360,
    max: 360,
    passo: 1,
    valor: est.ang,
    formato: deg,
    aoMudar: mudar('ang'),
  });
  const sPhi: Slider = slider(grupoEuler, {
    rotulo: t('Rolagem φ (x)', 'Roll φ (x)'),
    min: -180,
    max: 180,
    passo: 1,
    valor: 0,
    formato: deg,
    aoMudar: mudar('phi'),
  });
  const sTheta: Slider = slider(grupoEuler, {
    rotulo: t('Arfagem θ (y)', 'Pitch θ (y)'),
    min: -90,
    max: 90,
    passo: 1,
    valor: 0,
    formato: deg,
    aoMudar: mudar('theta'),
  });
  const sPsi: Slider = slider(grupoEuler, {
    rotulo: t('Guinada ψ (z)', 'Yaw ψ (z)'),
    min: -180,
    max: 180,
    passo: 1,
    valor: 0,
    formato: deg,
    aoMudar: mudar('psi'),
  });

  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Trocar q por −q', 'Swap q for −q'), () => {
    est.sinal *= -1;
    nota =
      est.sinal < 0
        ? t(
            'Os quatro números trocaram de sinal, mas o drone não se mexeu: q e −q são a MESMA rotação (girar θ em torno de n = girar 360° − θ em torno de −n).',
            'All four numbers flipped sign, but the drone did not move: q and −q are the SAME rotation (θ about n = 360° − θ about −n).',
          )
        : '';
    recalcular();
  });
  botao(botoes, t('Girar 360°', 'Rotate 360°'), () => {
    animarAngulo(est.ang, est.ang + 360, () => {
      nota = t(
        'Depois de 360° o drone voltou à mesma pose, mas q virou −q (o ângulo dentro do quatérnio é θ/2). Só com 720° q volta a ser o mesmo.',
        'After 360° the drone is back in the same pose, but q became −q (the angle inside the quaternion is θ/2). Only after 720° is q the same again.',
      );
    });
  });
  botao(botoes, t('x 90° e depois z 90°', 'x 90° then z 90°'), () => compor(true));
  botao(botoes, t('z 90° e depois x 90°', 'z 90° then x 90°'), () => compor(false));
  botaoQuebrar(botoes, 'Gimbal lock (Euler)', () => {
    seletorModo().value = 'euler';
    seletorModo().dispatchEvent(new Event('change'));
    sTheta.valor = 90;
    sPhi.valor = 40;
    sPsi.valor = 0;
    nota = t(
      'Arfagem em 90°: agora mexa na rolagem φ e depois na guinada ψ. As duas fazem o drone girar em torno do MESMO eixo (o eixo vertical do mundo): perdemos um grau de liberdade. E os valores de Euler lidos de volta não batem com os sliders, porque φ e ψ deixaram de ser únicos.',
      'Pitch at 90°: now move roll φ and then yaw ψ. Both spin the drone about the SAME axis (the world vertical): we lost a degree of freedom. And the Euler angles read back no longer match the sliders, because φ and ψ are no longer unique.',
    );
    mostrar();
  });
  const seletorModo = () => controles.querySelector('select')!;

  function compor(xPrimeiro: boolean) {
    seletorModo().value = 'eixo';
    seletorModo().dispatchEvent(new Event('change'));
    const qx = deEixoAngulo(EX, Math.PI / 2);
    const qz = deEixoAngulo(EZ, Math.PI / 2);
    // Com eixos do corpo, "primeiro a, depois b" é q = a ⊗ b.
    q = xPrimeiro ? mul(qx, qz) : mul(qz, qx);
    nota = xPrimeiro
      ? t(
          'q = qx ⊗ qz: primeiro rola 90° em x, depois gira 90° no z do PRÓPRIO corpo (que agora aponta para o lado). Compare com o outro botão: a ordem muda o resultado, a multiplicação de quatérnios não é comutativa.',
          "q = qx ⊗ qz: first roll 90° about x, then turn 90° about the body's OWN z (which now points sideways). Compare with the other button: order changes the result, quaternion multiplication is not commutative.",
        )
      : t(
          'q = qz ⊗ qx: primeiro gira 90° em z (vira para o norte), depois rola 90° no x do corpo. Resultado diferente do outro botão.',
          'q = qz ⊗ qx: first turn 90° about z (now facing north), then roll 90° about the body x. A different result from the other button.',
        );
    mostrar();
  }

  let animacao: { de: number; ate: number; t: number; fim: () => void } | null = null;
  function animarAngulo(de: number, ate: number, fim: () => void) {
    seletorModo().value = 'eixo';
    seletorModo().dispatchEvent(new Event('change'));
    animacao = { de, ate, t: 0, fim };
  }

  animarQuandoVisivel(raiz, (dt) => {
    if (animacao) {
      animacao.t = Math.min(1, animacao.t + dt / 3);
      const a = animacao.de + (animacao.ate - animacao.de) * animacao.t;
      // Sem passar pelo slider (que vai só até 360°): o quatérnio mostra θ/2 de verdade.
      q = deEixoAngulo(eixoAtual(), (a * Math.PI) / 180);
      if (est.sinal < 0) q = { w: -q.w, x: -q.x, y: -q.y, z: -q.z };
      mostrar();
      if (animacao.t >= 1) {
        const f = animacao.fim;
        animacao = null;
        f();
        mostrar();
        sAng.input.value = String(est.ang);
      }
    }
    orbita.update();
    renderer.render(cena, camera);
  });

  recalcular();
}
