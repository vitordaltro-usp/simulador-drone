import {
  BoxGeometry,
  BufferGeometry,
  Color,
  DirectionalLight,
  EdgesGeometry,
  Float32BufferAttribute,
  Group,
  HemisphereLight,
  InstancedMesh,
  Line,
  LineBasicMaterial,
  LineSegments,
  Matrix4,
  Mesh,
  MeshStandardMaterial,
  Points,
  PointsMaterial,
  SphereGeometry,
  Vector3,
  type Object3D,
  type Raycaster,
} from 'three';
import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { posicaoThreeParaEnu, type Vec3ENU } from './enuParaThree';

/**
 * Desenho do mapa de voxels e do plano (Fase 3). Fica dentro do grupo
 * `mundoENU` da Cena3D, então tudo aqui é descrito direto em ENU.
 *
 *   blocos         InstancedMesh: um cubo por voxel ocupado
 *   cspace         cubos translúcidos: células bloqueadas só pela inflação
 *   expandidas     pontos: células que o A* fechou, coloridas pela ordem
 *   caminhoBruto   linha fina: centros das células do A*
 *   caminho        linha grossa: waypoints depois da simplificação
 *   largada/chegada esferas verde/vermelha
 *   cursor         caixa de arame na célula sob o mouse
 */

const COR_BLOCO = 0x8e99a8;
const COR_CSPACE = 0xffb224;
const COR_BRUTO = 0x8b949e;
const COR_CAMINHO = 0x00a2c7;

export class VoxelsVisual {
  readonly raiz = new Group();
  private blocos: InstancedMesh | null = null;
  /** célula de cada instância de `blocos` */
  private celulasBlocos: Indice3[] = [];
  private cspace: InstancedMesh | null = null;
  private expandidas: Points | null = null;
  private readonly linhas = new Group();
  private readonly grade = new Group();
  private readonly largada: Mesh;
  private readonly chegada: Mesh;
  private readonly cursor: LineSegments;
  private res = 1;

  constructor() {
    const esfera = new SphereGeometry(1, 20, 14);
    this.largada = new Mesh(esfera, new MeshStandardMaterial({ color: 0x30a46c }));
    this.chegada = new Mesh(esfera, new MeshStandardMaterial({ color: 0xe5484d }));
    this.cursor = new LineSegments(
      new EdgesGeometry(new BoxGeometry(1, 1, 1)),
      new LineBasicMaterial({ color: 0xffffff }),
    );
    this.cursor.visible = false;
    // Luz de cima e de lado (em ENU) para as faces dos blocos terem tons diferentes.
    const luz = new DirectionalLight(0xffffff, 1.2);
    luz.position.set(-4, -6, 10);
    this.raiz.add(luz, new HemisphereLight(0xbfd4ff, 0x20242b, 0.8));
    this.raiz.add(this.grade, this.linhas, this.largada, this.chegada, this.cursor);
  }

  private static liberar(o: Object3D | null): void {
    if (!o) return;
    o.removeFromParent();
    o.traverse((x) => {
      const m = x as Mesh;
      m.geometry?.dispose();
    });
  }

  private cubos(
    grade: GradeVoxels,
    celulas: Indice3[],
    material: MeshStandardMaterial,
    lado: number,
  ): InstancedMesh {
    const r = grade.resolucao * lado;
    const mesh = new InstancedMesh(new BoxGeometry(r, r, r), material, Math.max(1, celulas.length));
    const m = new Matrix4();
    celulas.forEach((c, n) => {
      const p = grade.centro(c);
      mesh.setMatrixAt(n, m.makeTranslation(p.x, p.y, p.z));
    });
    mesh.count = celulas.length;
    mesh.instanceMatrix.needsUpdate = true;
    mesh.computeBoundingSphere();
    return mesh;
  }

  /** Redesenha os blocos do mundo (chamar após cada edição). */
  definirMundo(mundo: GradeVoxels): void {
    VoxelsVisual.liberar(this.blocos);
    this.res = mundo.resolucao;
    this.celulasBlocos = mundo.ocupadas();
    this.blocos = this.cubos(
      mundo,
      this.celulasBlocos,
      new MeshStandardMaterial({ color: COR_BLOCO, roughness: 0.9 }),
      1,
    );
    // Cor levemente diferente por altura, para dar noção de profundidade.
    const cor = new Color();
    this.celulasBlocos.forEach((c, n) => {
      cor.setHex(COR_BLOCO).offsetHSL(0, 0, 0.03 * c.k - 0.08);
      this.blocos!.setColorAt(n, cor);
    });
    this.raiz.add(this.blocos);
    this.desenharGrade(mundo);
    const raio = Math.min(0.12, mundo.resolucao * 0.25);
    this.largada.scale.setScalar(raio);
    this.chegada.scale.setScalar(raio);
    this.cursor.scale.setScalar(mundo.resolucao * 1.02);
  }

  /** Linhas do chão a cada voxel e contorno do volume do mapa. */
  private desenharGrade(mundo: GradeVoxels): void {
    this.grade.clear();
    const { min, max } = mundo.limites;
    const pts: number[] = [];
    for (let i = 0; i <= mundo.dims.nx; i++) {
      const x = min.x + i * mundo.resolucao;
      pts.push(x, min.y, 0.001, x, max.y, 0.001);
    }
    for (let j = 0; j <= mundo.dims.ny; j++) {
      const y = min.y + j * mundo.resolucao;
      pts.push(min.x, y, 0.001, max.x, y, 0.001);
    }
    const geo = new BufferGeometry();
    geo.setAttribute('position', new Float32BufferAttribute(pts, 3));
    this.grade.add(
      new LineSegments(
        geo,
        new LineBasicMaterial({ color: 0x2d333b, transparent: true, opacity: 0.8 }),
      ),
    );
    const caixa = new LineSegments(
      new EdgesGeometry(new BoxGeometry(max.x - min.x, max.y - min.y, max.z - min.z)),
      new LineBasicMaterial({ color: 0x3a3f44 }),
    );
    caixa.position.set((min.x + max.x) / 2, (min.y + max.y) / 2, (min.z + max.z) / 2);
    this.grade.add(caixa);
  }

  definirPontos(mundo: GradeVoxels, largada: Indice3, chegada: Indice3): void {
    const a = mundo.centro(largada);
    const b = mundo.centro(chegada);
    this.largada.position.set(a.x, a.y, a.z);
    this.chegada.position.set(b.x, b.y, b.z);
  }

  /** Células bloqueadas pela inflação (estão no C-space mas não no mundo). */
  definirCspace(mundo: GradeVoxels | null, cspace: GradeVoxels | null): void {
    VoxelsVisual.liberar(this.cspace);
    this.cspace = null;
    if (!mundo || !cspace) return;
    const extras = cspace.ocupadas().filter((c) => !mundo.ocupado(c.i, c.j, c.k));
    if (extras.length === 0) return;
    this.cspace = this.cubos(
      cspace,
      extras,
      new MeshStandardMaterial({
        color: COR_CSPACE,
        transparent: true,
        opacity: 0.12,
        depthWrite: false,
      }),
      0.96,
    );
    this.raiz.add(this.cspace);
  }

  /** Células expandidas pelo A*, do azul (primeiras) ao amarelo (últimas). */
  definirExpandidas(grade: GradeVoxels | null, ordem: readonly number[]): void {
    VoxelsVisual.liberar(this.expandidas);
    this.expandidas = null;
    if (!grade || ordem.length === 0) return;
    const pos: number[] = [];
    const cores: number[] = [];
    const cor = new Color();
    ordem.forEach((n, idx) => {
      const p = grade.centro(grade.celulaDoIndice(n));
      pos.push(p.x, p.y, p.z);
      cor.setHSL(0.6 - 0.45 * (idx / Math.max(1, ordem.length - 1)), 0.9, 0.55);
      cores.push(cor.r, cor.g, cor.b);
    });
    const geo = new BufferGeometry();
    geo.setAttribute('position', new Float32BufferAttribute(pos, 3));
    geo.setAttribute('color', new Float32BufferAttribute(cores, 3));
    this.expandidas = new Points(
      geo,
      new PointsMaterial({
        size: grade.resolucao * 0.18,
        vertexColors: true,
        transparent: true,
        opacity: 0.8,
      }),
    );
    this.raiz.add(this.expandidas);
  }

  definirCaminho(bruto: readonly Vec3ENU[], waypoints: readonly Vec3ENU[]): void {
    this.linhas.traverse((o) => (o as Mesh).geometry?.dispose());
    this.linhas.clear();
    const linha = (pts: readonly Vec3ENU[], cor: number, opacidade: number) => {
      const geo = new BufferGeometry().setFromPoints(pts.map((p) => new Vector3(p.x, p.y, p.z)));
      return new Line(
        geo,
        new LineBasicMaterial({ color: cor, transparent: true, opacity: opacidade }),
      );
    };
    if (bruto.length > 1) this.linhas.add(linha(bruto, COR_BRUTO, 0.7));
    if (waypoints.length > 1) {
      this.linhas.add(linha(waypoints, COR_CAMINHO, 1));
      const geo = new SphereGeometry(this.res * 0.06, 10, 8);
      const mat = new MeshStandardMaterial({ color: COR_CAMINHO });
      for (const p of waypoints.slice(1, -1)) {
        const m = new Mesh(geo, mat);
        m.position.set(p.x, p.y, p.z);
        this.linhas.add(m);
      }
    }
  }

  /**
   * Fase 6: o mundo verdadeiro como "fantasma" (translúcido), para comparar
   * com o mapa que o drone constrói. opacidade 1 = normal; 0 = escondido.
   */
  opacidadeMundo(opacidade: number): void {
    if (!this.blocos) return;
    const mat = this.blocos.material as MeshStandardMaterial;
    mat.transparent = opacidade < 1;
    mat.opacity = opacidade;
    mat.depthWrite = opacidade >= 1;
    mat.needsUpdate = true;
    this.blocos.visible = opacidade > 0;
  }

  mostrar(o: { cspace?: boolean; expandidas?: boolean; bruto?: boolean }): void {
    if (this.cspace && o.cspace !== undefined) this.cspace.visible = o.cspace;
    if (this.expandidas && o.expandidas !== undefined) this.expandidas.visible = o.expandidas;
    if (o.bruto !== undefined && this.linhas.children[0]) this.linhas.children[0].visible = o.bruto;
  }

  definirCursor(grade: GradeVoxels, c: Indice3 | null, cor = 0xffffff): void {
    this.cursor.visible = c !== null && grade.dentro(c.i, c.j, c.k);
    if (!c) return;
    const p = grade.centro(c);
    this.cursor.position.set(p.x, p.y, p.z);
    (this.cursor.material as LineBasicMaterial).color.setHex(cor);
  }

  /**
   * O que está sob o raio do mouse:
   *   bloco  voxel ocupado atingido (para apagar)
   *   vazio  célula livre encostada na face atingida, ou no chão (para adicionar)
   * Ambos em índices da grade; null se o raio não toca nada.
   */
  alvo(raio: Raycaster, grade: GradeVoxels): { bloco: Indice3 | null; vazio: Indice3 } | null {
    if (this.blocos && this.blocos.count > 0) {
      const hit = raio.intersectObject(this.blocos, false)[0];
      if (hit && hit.instanceId !== undefined && hit.face) {
        const bloco = this.celulasBlocos[hit.instanceId];
        if (bloco) {
          // normal da face no referencial da malha = ENU (a malha só tem translação)
          const n = hit.face.normal;
          return {
            bloco,
            vazio: {
              i: bloco.i + Math.round(n.x),
              j: bloco.j + Math.round(n.y),
              k: bloco.k + Math.round(n.z),
            },
          };
        }
      }
    }
    // Chão: o plano z = 0 em ENU é y = 0 no Three.js.
    const c = this.celulaNoPlano(raio, grade, 0);
    return c ? { bloco: null, vazio: c } : null;
  }

  /**
   * Célula da camada k onde o raio cruza o plano horizontal da BASE dessa
   * camada (z = origem + k·res), ou null. Usado ao arrastar o pincel: o traço
   * todo fica na mesma camada, sem "subir" pelos blocos recém-criados.
   */
  celulaNoPlano(raio: Raycaster, grade: GradeVoxels, k: number): Indice3 | null {
    const o = raio.ray.origin;
    const d = raio.ray.direction;
    if (Math.abs(d.y) < 1e-9) return null;
    const zPlano = grade.origem_W.z + k * grade.resolucao;
    const t = (zPlano - o.y) / d.y; // Three.y = ENU.z
    if (t <= 0) return null;
    const p = posicaoThreeParaEnu(o.x + t * d.x, o.y + t * d.y, o.z + t * d.z);
    const c = grade.celulaDe({ x: p.x, y: p.y, z: zPlano + grade.resolucao / 2 });
    return grade.dentro(c.i, c.j, c.k) ? c : null;
  }
}
