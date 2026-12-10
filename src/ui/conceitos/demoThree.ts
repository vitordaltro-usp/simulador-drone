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
  grade.name = 'GridHelper (chão)';
  cena.add(grade);

  // Setas dos eixos: ENU (leste, norte, cima) desenhadas já convertidas.
  const seta = (enu: [number, number, number], cor: number, nome: string) => {
    const [x, y, z] = posicaoEnuParaThree({ x: enu[0], y: enu[1], z: enu[2] });
    const a = new ArrowHelper(new Vector3(x, y, z), new Vector3(0, 0, 0), 1.2, cor, 0.12, 0.07);
    a.name = nome;
    return a;
  };
  const eixos = new Group();
  eixos.name = 'Eixos ENU';
  eixos.add(
    seta([1, 0, 0], 0xe5484d, 'x leste'),
    seta([0, 1, 0], 0x30a46c, 'y norte'),
    seta([0, 0, 1], 0x3e63dd, 'z cima'),
  );
  cena.add(eixos);

  const material = new MeshStandardMaterial({ color: 0x8b5a3c, roughness: 0.8 });
  const caixa = new Mesh(new BoxGeometry(0.5, 1.5, 0.5), material);
  caixa.name = 'Mesh (parede)';
  // parede em ENU (2, 0, 0,75): leste do drone
  caixa.position.set(...posicaoEnuParaThree({ x: 2, y: 0, z: 0.75 }));
  cena.add(caixa);

  const drone = criarDroneVisual();
  drone.raiz.scale.setScalar(4);
  drone.raiz.name = 'Group (drone)';
  cena.add(drone.raiz);
  const fantasma = criarDroneVisual();
  fantasma.raiz.scale.setScalar(4);
  fantasma.raiz.name = 'Group (drone sem conversão)';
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
      <div><b>Grafo de cena</b> (o que o renderer desenha):</div>
      ${arvore(cena)}
      <div style="margin-top:6px">Drone no núcleo (ENU): (${fmt(pos_W.x, 1)}, ${fmt(pos_W.y, 1)}, ${fmt(pos_W.z, 1)})</div>
      <div>No Three.js (y para cima): (${fmt(x, 1)}, ${fmt(y, 1)}, ${fmt(z, 1)})</div>
      ${cena.children.includes(fantasma.raiz) ? '<div class="aviso">O drone transparente recebeu os números de ENU sem conversão: o "norte" virou altura e a altura virou "sul", então ele está no lugar errado e virado para o lado errado.</div>' : ''}`;
  };

  seletor(
    controles,
    'Câmera',
    [
      ['persp', 'Perspectiva (como um olho)'],
      ['orto', 'Ortográfica (sem perspectiva)'],
    ] as const,
    'persp',
    (v) => {
      camera = v === 'persp' ? persp : orto;
    },
  );
  slider(controles, {
    rotulo: 'Campo de visão (FOV)',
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
    rotulo: 'Luz ambiente',
    min: 0,
    max: 2,
    passo: 0.05,
    valor: 0.6,
    formato: (v) => fmt(v, 2),
    aoMudar: (v) => (ambiente.intensity = v),
  });
  caixaMarcar(controles, 'Luz direcional (sol)', true, (v) => (sol.visible = v));
  caixaMarcar(controles, 'Malha em arame (wireframe)', false, (v) => {
    material.wireframe = v;
    drone.raiz.traverse((o) => {
      const m = (o as Mesh).material as MeshStandardMaterial | undefined;
      if (m && 'wireframe' in m) m.wireframe = v;
    });
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  botao(botoes, 'Só o drone certo', () => {
    cena.remove(fantasma.raiz);
    mostrar();
  });
  botaoQuebrar(botoes, 'Esquecer a conversão ENU → Three', () => {
    cena.add(fantasma.raiz);
    mostrar();
  });

  animarQuandoVisivel(raiz, (dt) => {
    drone.girarHelices(dt);
    orbita.update();
    orto.position.copy(persp.position);
    orto.quaternion.copy(persp.quaternion);
    renderer.render(cena, camera);
  });
  mostrar();
}
