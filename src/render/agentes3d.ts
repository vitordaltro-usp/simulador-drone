import {
  BoxGeometry,
  BufferGeometry,
  CapsuleGeometry,
  Float32BufferAttribute,
  Group,
  InstancedMesh,
  LineBasicMaterial,
  LineSegments,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  SphereGeometry,
  type Material,
} from 'three';
import type { Vec3ENU } from './enuParaThree';

/**
 * Desenho da Fase 5, dentro do grupo `mundoENU` (tudo em ENU):
 *   agentes      pássaros (esfera laranja com asas) e pessoas (cápsula roxa);
 *                ficam mais claros quando o sensor está vendo
 *   previsões    linha amarela de cada trilha até onde ela vai estar em H s
 *   marcadas     cubos vermelhos translúcidos: rastro futuro no mapa de crença
 *   alcance      esfera de arame em volta do drone (alcance do sensor)
 */

export interface AgenteDesenho {
  id: number;
  tipo: 'passaro' | 'pessoa';
  pos_W: Vec3ENU;
  vel_W: Vec3ENU;
  raio: number;
  alturaTotal: number;
  visto: boolean;
  ameaca: boolean;
}

export interface TrilhaDesenho {
  pos_W: Vec3ENU;
  previsto_W: Vec3ENU;
  /** altura do ponto de referência ao centro do desenho (pessoa ≈ 0,85 m) */
  dz: number;
}

const COR = {
  passaro: 0xff8a3d,
  pessoa: 0xa77bf3,
  ameaca: 0xff3b3b,
  previsao: 0xffd23f,
  marcada: 0xe5484d,
};

export class AgentesVisual {
  readonly raiz = new Group();
  private readonly agentes = new Group();
  private readonly meshes = new Map<number, Group>();
  private previsoes: LineSegments | null = null;
  private marcadas: InstancedMesh | null = null;
  private readonly alcance: Mesh;
  private readonly matMarcada = new MeshStandardMaterial({
    color: COR.marcada,
    transparent: true,
    opacity: 0.18,
    depthWrite: false,
  });

  constructor() {
    this.alcance = new Mesh(
      new SphereGeometry(1, 24, 16),
      new MeshBasicMaterial({ color: 0x00a2c7, wireframe: true, transparent: true, opacity: 0.08 }),
    );
    this.raiz.add(this.agentes, this.alcance);
  }

  limpar(): void {
    for (const g of this.meshes.values()) g.removeFromParent();
    this.meshes.clear();
    this.definirPrevisoes([]);
    this.definirMarcadas(null);
  }

  private criar(a: AgenteDesenho): Group {
    const g = new Group();
    const mat = new MeshStandardMaterial({ color: COR[a.tipo], emissive: 0x000000 });
    if (a.tipo === 'passaro') {
      // corpo pequeno + asas (o raio de colisão inclui as asas abertas)
      g.add(new Mesh(new SphereGeometry(a.raio * 0.4, 14, 10), mat));
      const asa = new Mesh(new BoxGeometry(a.raio * 0.5, a.raio * 2, a.raio * 0.08), mat);
      g.add(asa);
    } else {
      // CapsuleGeometry fica de pé no eixo y; aqui estamos em ENU (z para cima)
      const geo = new CapsuleGeometry(a.raio, a.alturaTotal - 2 * a.raio, 6, 14);
      geo.rotateX(Math.PI / 2);
      const corpo = new Mesh(geo, mat);
      corpo.position.z = a.alturaTotal / 2;
      g.add(corpo);
    }
    // contorno translúcido do volume de colisão (só para o pássaro, que é pequeno)
    if (a.tipo === 'passaro') {
      g.add(
        new Mesh(
          new SphereGeometry(a.raio, 14, 10),
          new MeshBasicMaterial({ color: COR.passaro, transparent: true, opacity: 0.15 }),
        ),
      );
    }
    this.agentes.add(g);
    this.meshes.set(a.id, g);
    return g;
  }

  /** Atualiza posições e cores (chamar todo quadro). */
  definirAgentes(lista: readonly AgenteDesenho[]): void {
    const vivos = new Set<number>();
    for (const a of lista) {
      vivos.add(a.id);
      const g = this.meshes.get(a.id) ?? this.criar(a);
      g.position.set(a.pos_W.x, a.pos_W.y, a.pos_W.z);
      // pássaro: asas perpendiculares ao voo
      if (a.tipo === 'passaro' && Math.hypot(a.vel_W.x, a.vel_W.y) > 0.05)
        g.rotation.z = Math.atan2(a.vel_W.y, a.vel_W.x);
      const mat = (g.children[0] as Mesh).material as MeshStandardMaterial;
      mat.color.setHex(a.ameaca ? COR.ameaca : COR[a.tipo]);
      mat.emissive.setHex(a.visto ? 0x333333 : 0x000000);
    }
    for (const [id, g] of this.meshes) {
      if (!vivos.has(id)) {
        g.removeFromParent();
        this.meshes.delete(id);
      }
    }
  }

  definirPrevisoes(trilhas: readonly TrilhaDesenho[]): void {
    if (this.previsoes) {
      this.previsoes.removeFromParent();
      this.previsoes.geometry.dispose();
      this.previsoes = null;
    }
    if (trilhas.length === 0) return;
    const pos: number[] = [];
    for (const t of trilhas) {
      pos.push(
        t.pos_W.x,
        t.pos_W.y,
        t.pos_W.z + t.dz,
        t.previsto_W.x,
        t.previsto_W.y,
        t.previsto_W.z + t.dz,
      );
    }
    const geo = new BufferGeometry();
    geo.setAttribute('position', new Float32BufferAttribute(pos, 3));
    this.previsoes = new LineSegments(geo, new LineBasicMaterial({ color: COR.previsao }));
    this.raiz.add(this.previsoes);
  }

  /** Células marcadas pelos obstáculos no mapa de crença (centros e lado). */
  definirMarcadas(centros: readonly Vec3ENU[] | null, lado = 0.5): void {
    if (this.marcadas) {
      this.marcadas.removeFromParent();
      this.marcadas.geometry.dispose();
      this.marcadas = null;
    }
    if (!centros || centros.length === 0) return;
    const r = lado * 0.96;
    const mesh = new InstancedMesh(
      new BoxGeometry(r, r, r),
      this.matMarcada as Material,
      centros.length,
    );
    const m = new Matrix4();
    centros.forEach((p, n) => mesh.setMatrixAt(n, m.makeTranslation(p.x, p.y, p.z)));
    mesh.instanceMatrix.needsUpdate = true;
    mesh.computeBoundingSphere();
    this.marcadas = mesh;
    this.raiz.add(mesh);
  }

  mostrarMarcadas(v: boolean): void {
    if (this.marcadas) this.marcadas.visible = v;
  }

  definirAlcance(centro: Vec3ENU, raio: number, visivel: boolean): void {
    this.alcance.visible = visivel;
    this.alcance.position.set(centro.x, centro.y, centro.z);
    this.alcance.scale.setScalar(raio);
  }
}
