import {
  AmbientLight,
  AxesHelper,
  BufferAttribute,
  BufferGeometry,
  Color,
  DirectionalLight,
  GridHelper,
  Group,
  Line,
  LineBasicMaterial,
  LineDashedMaterial,
  Matrix4,
  Mesh,
  MeshStandardMaterial,
  PerspectiveCamera,
  Plane,
  Quaternion,
  Raycaster,
  Scene,
  SphereGeometry,
  Vector2,
  Vector3,
  WebGLRenderer,
} from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import {
  posicaoEnuParaThree,
  posicaoThreeParaEnu,
  ROTACAO_ENU_PARA_THREE,
  type QuatENU,
  type Vec3ENU,
} from './enuParaThree';
import { BRACO_VISUAL, criarDroneVisual, type DroneVisual } from './modeloDrone';

/**
 * Cena 3D da Fase 2. Só LÊ o estado da simulação; nunca altera.
 *
 * Tudo que é do mundo fica dentro do grupo `mundoENU` e é descrito direto em
 * ENU; a conversão para o y-up do Three.js é a rotação desse grupo
 * (docs/convencoes.md). As câmeras "seguir" e "livre" ficam fora do grupo e
 * usam posicaoEnuParaThree; a FPV vai presa ao corpo do drone.
 */

export type NomeCamera = 'seguir' | 'livre' | 'fpv';

const TAM_RASTRO = 1500;

export class Cena3D {
  readonly renderer: WebGLRenderer;
  readonly cena = new Scene();
  readonly mundoENU = new Group();
  /** pose do drone (posição + atitude), em ENU */
  readonly corpo = new Group();
  readonly drone: DroneVisual;
  private readonly modelo: Group;
  private readonly alvo: Mesh;
  private readonly waypoints = new Group();
  private readonly rastro: Line;
  private readonly posRastro = new Float32Array(TAM_RASTRO * 3);
  private nRastro = 0;

  readonly cameraLivre: PerspectiveCamera;
  readonly cameraSeguir: PerspectiveCamera;
  readonly cameraFpv: PerspectiveCamera;
  readonly orbita: OrbitControls;
  camera: NomeCamera = 'seguir';

  constructor(private readonly container: HTMLElement) {
    this.renderer = new WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(this.renderer.domElement);

    this.cena.background = new Color(0x11151c);
    this.mundoENU.quaternion.set(...ROTACAO_ENU_PARA_THREE);
    this.cena.add(this.mundoENU);

    // Chão: grade de 40 m com linhas a cada 1 m (fica fora do mundoENU porque
    // o GridHelper já nasce no plano horizontal do Three.js).
    this.cena.add(new GridHelper(40, 40, 0x3a3f44, 0x24292e));
    this.mundoENU.add(new AxesHelper(0.5)); // x leste (vermelho), y norte (verde), z cima (azul)
    this.cena.add(new AmbientLight(0xffffff, 0.6));
    const sol = new DirectionalLight(0xffffff, 1.5);
    sol.position.set(3, 5, 2);
    this.cena.add(sol);

    // Drone: `corpo` recebe a pose; o modelo dentro dele tem escala visual.
    this.drone = criarDroneVisual();
    this.modelo = this.drone.raiz;
    this.corpo.add(this.modelo);
    this.mundoENU.add(this.corpo);

    this.alvo = new Mesh(
      new SphereGeometry(0.015, 16, 12),
      new MeshStandardMaterial({ color: 0x30a46c, transparent: true, opacity: 0.6 }),
    );
    this.mundoENU.add(this.alvo, this.waypoints);

    const geoRastro = new BufferGeometry();
    // BufferAttribute usa o MESMO array (Float32BufferAttribute faria uma cópia).
    geoRastro.setAttribute('position', new BufferAttribute(this.posRastro, 3));
    geoRastro.setDrawRange(0, 0);
    this.rastro = new Line(geoRastro, new LineBasicMaterial({ color: 0x00a2c7 }));
    this.rastro.frustumCulled = false;
    this.mundoENU.add(this.rastro);

    const aspecto = 1;
    this.cameraLivre = new PerspectiveCamera(50, aspecto, 0.01, 300);
    this.cameraLivre.position.set(3, 3, 4);
    this.orbita = new OrbitControls(this.cameraLivre, this.renderer.domElement);
    this.orbita.target.set(0, 1, 0);
    this.orbita.enableDamping = true;

    this.cameraSeguir = new PerspectiveCamera(60, aspecto, 0.01, 300);
    this.cameraSeguir.position.set(-1, 1.5, 0);

    // FPV: a câmera do Three.js olha para −z com y para cima. No corpo (FLU),
    // queremos olhar para +x com z para cima: x_cam → −y_B, y_cam → +z_B, z_cam → −x_B.
    this.cameraFpv = new PerspectiveCamera(100, aspecto, 0.005, 300);
    const base = new Quaternion().setFromRotationMatrix(
      new Matrix4().makeBasis(new Vector3(0, -1, 0), new Vector3(0, 0, 1), new Vector3(-1, 0, 0)),
    );
    // inclinação da câmera para cima, como num FPV real (20°)
    const inclinacao = new Quaternion().setFromAxisAngle(
      new Vector3(1, 0, 0),
      (20 * Math.PI) / 180,
    );
    this.cameraFpv.quaternion.copy(base.multiply(inclinacao));
    this.cameraFpv.position.set(0.03, 0, 0.01);
    this.corpo.add(this.cameraFpv);

    this.escalaVisual = 2;
    this.redimensionar();
  }

  /** Quantas vezes o drone é desenhado maior que o Crazyflie real (9 cm de ponta a ponta). */
  set escalaVisual(fator: number) {
    const real = 0.046 / BRACO_VISUAL;
    this.modelo.scale.setScalar(real * fator);
    this.alvo.scale.setScalar(Math.max(fator, 1));
  }

  /** Na FPV o modelo fica escondido (a câmera está dentro dele). */
  private atualizarVisibilidadeModelo(): void {
    this.modelo.visible = this.camera !== 'fpv';
  }

  get cameraAtiva(): PerspectiveCamera {
    if (this.camera === 'livre') return this.cameraLivre;
    if (this.camera === 'fpv') return this.cameraFpv;
    return this.cameraSeguir;
  }

  redimensionar(): void {
    const w = this.container.clientWidth;
    const h = this.container.clientHeight;
    this.renderer.setSize(w, h);
    for (const c of [this.cameraLivre, this.cameraSeguir, this.cameraFpv]) {
      c.aspect = w / h;
      c.updateProjectionMatrix();
    }
  }

  definirWaypoints(pontos: readonly Vec3ENU[]): void {
    this.waypoints.clear();
    const mat = new MeshStandardMaterial({ color: 0xffb224 });
    for (const p of pontos) {
      const m = new Mesh(new SphereGeometry(0.02, 12, 8), mat);
      m.position.set(p.x, p.y, p.z);
      this.waypoints.add(m);
    }
    if (pontos.length > 1) {
      const geo = new BufferGeometry().setFromPoints(
        [...pontos, pontos[0]!].map((p) => new Vector3(p.x, p.y, p.z)),
      );
      const linha = new Line(
        geo,
        new LineDashedMaterial({ color: 0xffb224, dashSize: 0.1, gapSize: 0.08 }),
      );
      linha.computeLineDistances();
      this.waypoints.add(linha);
    }
  }

  limparRastro(): void {
    this.nRastro = 0;
    this.rastro.geometry.setDrawRange(0, 0);
  }

  private adicionarRastro(p: Vec3ENU): void {
    if (this.nRastro === TAM_RASTRO) {
      this.posRastro.copyWithin(0, 3);
      this.nRastro--;
    }
    this.posRastro.set([p.x, p.y, p.z], this.nRastro * 3);
    this.nRastro++;
    const geo = this.rastro.geometry;
    geo.setDrawRange(0, this.nRastro);
    geo.attributes['position']!.needsUpdate = true;
  }

  /**
   * Atualiza a cena com o estado atual e desenha.
   * @param pos_W  posição do drone (ENU)
   * @param q_WB   atitude (corpo → mundo)
   * @param alvo_W referência de posição, ou null para esconder
   * @param motores velocidade dos motores, rad/s (para girar as hélices)
   */
  desenhar(
    pos_W: Vec3ENU,
    q_WB: QuatENU,
    alvo_W: Vec3ENU | null,
    motores: readonly number[],
    dt: number,
    registrarRastro: boolean,
  ): void {
    this.atualizarVisibilidadeModelo();
    this.corpo.position.set(pos_W.x, pos_W.y, pos_W.z);
    this.corpo.quaternion.set(q_WB.x, q_WB.y, q_WB.z, q_WB.w); // Three guarda (x, y, z, w)
    this.drone.girarHelices(dt, motores);
    this.alvo.visible = alvo_W !== null;
    if (alvo_W) this.alvo.position.set(alvo_W.x, alvo_W.y, alvo_W.z);
    if (registrarRastro) this.adicionarRastro(pos_W);

    const posThree = new Vector3(...posicaoEnuParaThree(pos_W));
    if (this.camera === 'seguir') {
      // Atrás e acima do drone, na direção do nariz projetado no chão.
      const nariz = new Vector3(1, 0, 0).applyQuaternion(this.corpo.quaternion);
      const rumo = Math.atan2(nariz.y, nariz.x);
      const desejada = new Vector3(
        ...posicaoEnuParaThree({
          x: pos_W.x - 0.8 * Math.cos(rumo),
          y: pos_W.y - 0.8 * Math.sin(rumo),
          z: pos_W.z + 0.35,
        }),
      );
      this.cameraSeguir.position.lerp(desejada, Math.min(1, 6 * dt));
      this.cameraSeguir.lookAt(posThree);
    } else if (this.camera === 'livre') {
      this.orbita.update();
    }
    this.renderer.render(this.cena, this.cameraAtiva);
  }

  /** Faz a câmera livre olhar para o drone. */
  centralizarOrbita(pos_W: Vec3ENU): void {
    this.orbita.target.set(...posicaoEnuParaThree(pos_W));
    this.orbita.update();
  }

  /** Raio que sai da câmera ativa e passa pelo pixel (x, y) da janela. */
  raioDoPixel(x: number, y: number): Raycaster {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new Vector2(((x - r.left) / r.width) * 2 - 1, -((y - r.top) / r.height) * 2 + 1);
    const raio = new Raycaster();
    raio.setFromCamera(ndc, this.cameraAtiva);
    return raio;
  }

  /**
   * Ponto do chão (z = 0, em ENU) sob o pixel (x, y) do canvas, ou null se o
   * raio não toca o chão (olhando para o céu).
   */
  pontoNoChao(x: number, y: number): Vec3ENU | null {
    const raio = this.raioDoPixel(x, y);
    const p = new Vector3();
    if (!raio.ray.intersectPlane(new Plane(new Vector3(0, 1, 0), 0), p)) return null;
    return posicaoThreeParaEnu(p.x, p.y, p.z);
  }
}
