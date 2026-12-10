import {
  AmbientLight,
  ArrowHelper,
  BoxGeometry,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  Mesh,
  MeshStandardMaterial,
  OrthographicCamera,
  PerspectiveCamera,
  Scene,
  Vector3,
  WebGLRenderer,
  type Camera,
  type Object3D,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { deEuler } from '../../core/quat';
import { vec3 } from '../../core/vec3';
import { posicaoEnuParaThree, quaternioEnuParaThree } from '../../render/enuParaThree';
import { criarDroneVisual } from '../../render/modeloDrone';
import {
  animarQuandoVisivel,
  botao,
  botaoQuebrar,
  caixaMarcar,
  el,
  fmt,
  seletor,
  slider,
  t,
} from './util';

/**
 * As peças de uma cena do Three.js (cena, câmera, luzes, malhas, renderer)
 * e a conversão ENU → "y para cima" de src/render/enuParaThree.ts.
 */
export function demoThree(raiz: HTMLElement): void {
  raiz.replaceChildren();
  const area = el('div', 'tela tela3d');
  const lado = el('div', 'lado');
  const controles = el('div', 'controles');
  const saida = el('div', 'saida');
  lado.append(controles, saida);
  raiz.append(area, lado);

  const cena = new Scene();
  cena.name = 'Scene';
  cena.background = new Color('#11151c');
  const renderer = new WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  area.append(renderer.domElement);

  const persp = new PerspectiveCamera(50, 1, 0.05, 100);
  persp.position.set(3.2, 2.4, 3.6);
  const orto = new OrthographicCamera(-3, 3, 2, -2, 0.05, 100);
  orto.position.copy(persp.position);
  let camera: Camera = persp;
  const orbita = new OrbitControls(persp, renderer.domElement);
  orbita.target.set(0.5, 0.6, -0.5);
  orbita.enableDamping = true;

  const ambiente = new AmbientLight(0xffffff, 0.6);
  ambiente.name = 'AmbientLight';
  const sol = new DirectionalLight(0xffffff, 1.6);
  sol.name = 'DirectionalLight';
  sol.position.set(3, 5, 2);
  cena.add(ambiente, sol);
  const grade = new GridHelper(6, 12, 0x2a313a, 0x1f252d);
  grade.name = t('GridHelper (chão)', 'GridHelper (ground)');
  cena.add(grade);

  // Setas dos eixos: ENU (leste, norte, cima) desenhadas já convertidas.
  const seta = (enu: [number, number, number], cor: number, nome: string) => {
    const [x, y, z] = posicaoEnuParaThree({ x: enu[0], y: enu[1], z: enu[2] });
    const a = new ArrowHelper(new Vector3(x, y, z), new Vector3(0, 0, 0), 1.2, cor, 0.12, 0.07);
    a.name = nome;
    return a;
  };
  const eixos = new Group();
  eixos.name = t('Eixos ENU', 'ENU axes');
  eixos.add(
    seta([1, 0, 0], 0xe5484d, t('x leste', 'x east')),
    seta([0, 1, 0], 0x30a46c, t('y norte', 'y north')),
    seta([0, 0, 1], 0x3e63dd, t('z cima', 'z up')),
  );
  cena.add(eixos);

  const material = new MeshStandardMaterial({ color: 0x8b5a3c, roughness: 0.8 });
  const caixa = new Mesh(new BoxGeometry(0.5, 1.5, 0.5), material);
  caixa.name = t('Mesh (parede)', 'Mesh (wall)');
  // parede em ENU (2, 0, 0,75): leste do drone
  caixa.position.set(...posicaoEnuParaThree({ x: 2, y: 0, z: 0.75 }));
  cena.add(caixa);

  const drone = criarDroneVisual();
  drone.raiz.scale.setScalar(4);
  drone.raiz.name = 'Group (drone)';
  cena.add(drone.raiz);
  const fantasma = criarDroneVisual();
  fantasma.raiz.scale.setScalar(4);
  fantasma.raiz.name = t('Group (drone sem conversão)', 'Group (unconverted drone)');
  fantasma.raiz.traverse((o) => {
    const m = (o as Mesh).material as MeshStandardMaterial | undefined;
    if (m && 'transparent' in m) {
      const c = m.clone();
      c.transparent = true;
      c.opacity = 0.35;
      (o as Mesh).material = c;
    }
  });

  // Pose do drone no NÚCLEO (ENU): 1 m ao norte, 1,2 m de altura, nariz para o norte, rolando 20°.
  const pos_W = vec3(0, 1, 1.2);
  const q_WB = deEuler({ phi: (20 * Math.PI) / 180, theta: 0, psi: Math.PI / 2 });
  drone.raiz.position.set(...posicaoEnuParaThree(pos_W));
  drone.raiz.quaternion.set(...quaternioEnuParaThree(q_WB));
  // O erro clássico: passar os números de ENU direto para o Three.js.
  fantasma.raiz.position.set(pos_W.x, pos_W.y, pos_W.z);
  fantasma.raiz.quaternion.set(q_WB.x, q_WB.y, q_WB.z, q_WB.w);

  const redimensionar = () => {
    const w = area.clientWidth;
    const h = area.clientHeight;
    renderer.setSize(w, h);
    persp.aspect = w / h;
    persp.updateProjectionMatrix();
    const a = w / h;
    orto.left = -2.5 * a;
    orto.right = 2.5 * a;
    orto.top = 2.5;
    orto.bottom = -2.5;
    orto.updateProjectionMatrix();
  };
  new ResizeObserver(redimensionar).observe(area);
  redimensionar();

  const arvore = (o: Object3D, nivel = 0): string => {
    if (!o.name) return '';
    const filhos = o.children.map((c) => arvore(c, nivel + 1)).join('');
    return `<div style="padding-left:${nivel * 14}px">${nivel ? '└ ' : ''}${o.name}</div>${nivel < 1 ? filhos : ''}`;
  };
  const mostrar = () => {
    const [x, y, z] = posicaoEnuParaThree(pos_W);
    saida.innerHTML = `
      <div>${t('<b>Grafo de cena</b> (o que o renderer desenha):', '<b>Scene graph</b> (what the renderer draws):')}</div>
      ${arvore(cena)}
      <div style="margin-top:6px">${t('Drone no núcleo (ENU):', 'Drone in the core (ENU):')} (${fmt(pos_W.x, 1)}, ${fmt(pos_W.y, 1)}, ${fmt(pos_W.z, 1)})</div>
      <div>${t('No Three.js (y para cima):', 'In Three.js (y up):')} (${fmt(x, 1)}, ${fmt(y, 1)}, ${fmt(z, 1)})</div>
      ${cena.children.includes(fantasma.raiz) ? `<div class="aviso">${t('O drone transparente recebeu os números de ENU sem conversão: o "norte" virou altura e a altura virou "sul", então ele está no lugar errado e virado para o lado errado.', 'The transparent drone received the ENU numbers without conversion: "north" became height and height became "south", so it is in the wrong place and facing the wrong way.')}</div>` : ''}`;
  };

  seletor(
    controles,
    t('Câmera', 'Camera'),
    [
      ['persp', t('Perspectiva (como um olho)', 'Perspective (like an eye)')],
      ['orto', t('Ortográfica (sem perspectiva)', 'Orthographic (no perspective)')],
    ] as const,
    'persp',
    (v) => {
      camera = v === 'persp' ? persp : orto;
    },
  );
  slider(controles, {
    rotulo: t('Campo de visão (FOV)', 'Field of view (FOV)'),
    min: 15,
    max: 110,
    passo: 1,
    valor: 50,
    formato: (v) => `${v.toFixed(0)}°`,
    aoMudar: (v) => {
      persp.fov = v;
      persp.updateProjectionMatrix();
    },
  });
  slider(controles, {
    rotulo: t('Luz ambiente', 'Ambient light'),
    min: 0,
    max: 2,
    passo: 0.05,
    valor: 0.6,
    formato: (v) => fmt(v, 2),
    aoMudar: (v) => (ambiente.intensity = v),
  });
  caixaMarcar(
    controles,
    t('Luz direcional (sol)', 'Directional light (sun)'),
    true,
    (v) => (sol.visible = v),
  );
  caixaMarcar(controles, t('Malha em arame (wireframe)', 'Wireframe mesh'), false, (v) => {
    material.wireframe = v;
    drone.raiz.traverse((o) => {
      const m = (o as Mesh).material as MeshStandardMaterial | undefined;
      if (m && 'wireframe' in m) m.wireframe = v;
    });
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, t('Só o drone certo', 'Only the correct drone'), () => {
    cena.remove(fantasma.raiz);
    mostrar();
  });
  botaoQuebrar(
    botoes,
    t('Esquecer a conversão ENU → Three', 'Forget the ENU → Three conversion'),
    () => {
      cena.add(fantasma.raiz);
      mostrar();
    },
  );

  animarQuandoVisivel(raiz, (dt) => {
    drone.girarHelices(dt);
    orbita.update();
    orto.position.copy(persp.position);
    orto.quaternion.copy(persp.quaternion);
    renderer.render(cena, camera);
  });
  mostrar();
}
