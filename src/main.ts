import {
  AmbientLight,
  AxesHelper,
  Clock,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  PerspectiveCamera,
  Quaternion,
  Scene,
  Vector3,
  WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ROTACAO_ENU_PARA_THREE } from './render/enuParaThree';
import { criarDroneVisual } from './render/modeloDrone';

// Hello world da Fase 0: só visualização, sem física.
// O drone paira a 1 m e gira devagar em guinada para mostrar as convenções.

const renderer = new WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const cena = new Scene();
cena.background = new Color(0x11151c);

// Tudo dentro de `mundoENU` é descrito em ENU (z para cima).
// A conversão para o y-up do Three.js acontece só nesta rotação.
const mundoENU = new Group();
mundoENU.quaternion.set(...ROTACAO_ENU_PARA_THREE);
cena.add(mundoENU);

const eixos = new AxesHelper(0.5); // vermelho = x (leste), verde = y (norte), azul = z (cima)
mundoENU.add(eixos);

// GridHelper já nasce no plano horizontal do Three.js, então fica fora de mundoENU.
cena.add(new GridHelper(10, 20, 0x3a3f44, 0x24292e));

cena.add(new AmbientLight(0xffffff, 0.6));
const sol = new DirectionalLight(0xffffff, 1.5);
sol.position.set(3, 5, 2);
cena.add(sol);

const drone = criarDroneVisual();
drone.raiz.position.set(0, 0, 1); // ENU: 1 m de altura
mundoENU.add(drone.raiz);

const camera = new PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.01, 200);
camera.position.set(1.4, 1.6, 1.6);
const controles = new OrbitControls(camera, renderer.domElement);
controles.target.set(0, 0.6, 0);
controles.enableDamping = true;
controles.update();

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

const relogio = new Clock();
const EIXO_Z_ENU = new Vector3(0, 0, 1);
const guinada = new Quaternion();
let psi = 0; // rad, guinada em torno de z (ENU)

renderer.setAnimationLoop(() => {
  // Limita o dt para a aba em segundo plano não gerar um salto enorme.
  const dt = Math.min(relogio.getDelta(), 0.1);
  psi += 0.3 * dt;
  guinada.setFromAxisAngle(EIXO_Z_ENU, psi);
  drone.raiz.quaternion.copy(guinada);
  drone.girarHelices(dt);
  controles.update();
  renderer.render(cena, camera);
});
