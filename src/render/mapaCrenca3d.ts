import {
  BoxGeometry,
  BufferGeometry,
  Color,
  DynamicDrawUsage,
  Float32BufferAttribute,
  Group,
  InstancedMesh,
  LineBasicMaterial,
  LineSegments,
  Matrix4,
  MeshStandardMaterial,
  Points,
  PointsMaterial,
} from 'three';
import type { Varredura } from '../perception/lidar';
import type { MapaOcupacao } from '../perception/mapaOcupacao';

/**
 * Desenho da Fase 6, dentro do grupo `mundoENU` (tudo em ENU):
 *   crença     cubos das células que o mapa acha ocupadas; a cor vai do
 *              amarelo (p ≈ 0,6, pouca certeza) ao azul-petróleo (p ≈ 0,97)
 *   livres     pontinhos nas células que o mapa SABE que estão livres
 *   nuvem      pontos medidos pelo LIDAR nas últimas varreduras, cor pela altura
 *   feixes     linhas do drone até cada ponto da varredura atual (uma amostra)
 *
 * O mundo verdadeiro continua no VoxelsVisual (translúcido nesta fase).
 */

const COR_INCERTA = new Color(0xffd23f);
const COR_CERTA = new Color(0x12a594);

export class MapaCrencaVisual {
  readonly raiz = new Group();
  private crenca: InstancedMesh | null = null;
  private livres: Points | null = null;
  private readonly nuvem: Points;
  private readonly feixes: LineSegments;
  private capacidadeNuvem = 0;
  private proximoPonto = 0;
  private pontosUsados = 0;
  /** quantas varreduras a nuvem guarda */
  varredurasNaNuvem = 10;
  /** desenha 1 a cada N feixes */
  amostraFeixes = 6;

  constructor() {
    this.nuvem = new Points(
      new BufferGeometry(),
      new PointsMaterial({ size: 0.04, vertexColors: true }),
    );
    this.nuvem.frustumCulled = false;
    this.feixes = new LineSegments(
      new BufferGeometry(),
      new LineBasicMaterial({ color: 0xff5a5a, transparent: true, opacity: 0.18 }),
    );
    this.feixes.frustumCulled = false;
    this.raiz.add(this.nuvem, this.feixes);
  }

  limpar(): void {
    this.crenca?.removeFromParent();
    this.crenca?.geometry.dispose();
    this.crenca = null;
    this.livres?.removeFromParent();
    this.livres?.geometry.dispose();
    this.livres = null;
    this.pontosUsados = 0;
    this.proximoPonto = 0;
    this.nuvem.geometry.setDrawRange(0, 0);
    this.feixes.geometry.setDrawRange(0, 0);
  }

  /** Redesenha os cubos do mapa de crença e os pontinhos das células livres. */
  atualizarMapa(mapa: MapaOcupacao, mostrarLivres: boolean): void {
    const g = mapa.grade;
    const total = g.total;
    if (!this.crenca || this.crenca.instanceMatrix.count !== total) {
      this.crenca?.removeFromParent();
      this.crenca?.geometry.dispose();
      const r = g.resolucao * 0.92;
      this.crenca = new InstancedMesh(
        new BoxGeometry(r, r, r),
        new MeshStandardMaterial({ roughness: 0.7, transparent: true, opacity: 0.9 }),
        total,
      );
      this.crenca.instanceMatrix.setUsage(DynamicDrawUsage);
      this.crenca.frustumCulled = false;
      this.raiz.add(this.crenca);
    }
    const m = new Matrix4();
    const cor = new Color();
    const livres: number[] = [];
    let n = 0;
    const lMax = mapa.config.lMax;
    for (let idx = 0; idx < total; idx++) {
      const e = mapa.estado(idx);
      if (e === 'desconhecida') continue;
      const c = g.centro(g.celulaDoIndice(idx));
      if (e === 'livre') {
        if (mostrarLivres) livres.push(c.x, c.y, c.z);
        continue;
      }
      this.crenca.setMatrixAt(n, m.makeTranslation(c.x, c.y, c.z));
      const certeza = Math.min(
        1,
        Math.max(0, (mapa.L[idx]! - mapa.config.limiarOcupado) / (lMax - 1)),
      );
      cor.copy(COR_INCERTA).lerp(COR_CERTA, certeza);
      this.crenca.setColorAt(n, cor);
      n++;
    }
    this.crenca.count = n;
    this.crenca.instanceMatrix.needsUpdate = true;
    if (this.crenca.instanceColor) this.crenca.instanceColor.needsUpdate = true;

    this.livres?.removeFromParent();
    this.livres?.geometry.dispose();
    this.livres = null;
    if (livres.length > 0) {
      const geo = new BufferGeometry();
      geo.setAttribute('position', new Float32BufferAttribute(livres, 3));
      this.livres = new Points(
        geo,
        new PointsMaterial({ color: 0x6ccff6, size: 0.05, transparent: true, opacity: 0.35 }),
      );
      this.raiz.add(this.livres);
    }
  }

  /** Junta os pontos da varredura à nuvem (anel das últimas N) e desenha os feixes. */
  adicionarVarredura(v: Varredura, alturaMax: number): void {
    const feixes = v.direcoes_W.length;
    const cap = feixes * this.varredurasNaNuvem;
    if (cap !== this.capacidadeNuvem) {
      this.capacidadeNuvem = cap;
      const geo = new BufferGeometry();
      geo.setAttribute('position', new Float32BufferAttribute(new Float32Array(cap * 3), 3));
      geo.setAttribute('color', new Float32BufferAttribute(new Float32Array(cap * 3), 3));
      this.nuvem.geometry.dispose();
      this.nuvem.geometry = geo;
      this.pontosUsados = 0;
      this.proximoPonto = 0;
      const nf = Math.ceil(feixes / this.amostraFeixes);
      const gf = new BufferGeometry();
      gf.setAttribute('position', new Float32BufferAttribute(new Float32Array(nf * 6), 3));
      this.feixes.geometry.dispose();
      this.feixes.geometry = gf;
    }
    const pos = this.nuvem.geometry.getAttribute('position') as Float32BufferAttribute;
    const cores = this.nuvem.geometry.getAttribute('color') as Float32BufferAttribute;
    const fpos = this.feixes.geometry.getAttribute('position') as Float32BufferAttribute;
    const cor = new Color();
    const o = v.origem_W;
    let nf = 0;
    for (let f = 0; f < feixes; f++) {
      const d = v.direcoes_W[f]!;
      const dist = v.distancias[f]!;
      const x = o.x + d.x * dist;
      const y = o.y + d.y * dist;
      const z = o.z + d.z * dist;
      if (f % this.amostraFeixes === 0) {
        fpos.setXYZ(2 * nf, o.x, o.y, o.z);
        fpos.setXYZ(2 * nf + 1, x, y, z);
        nf++;
      }
      if (v.tipos[f] === 'nada') continue;
      const i = this.proximoPonto;
      pos.setXYZ(i, x, y, z);
      // cor pela altura: chão vermelho → alto azul
      cor.setHSL(0.66 * Math.min(1, Math.max(0, z / alturaMax)), 0.9, 0.6);
      cores.setXYZ(i, cor.r, cor.g, cor.b);
      this.proximoPonto = (i + 1) % this.capacidadeNuvem;
      this.pontosUsados = Math.min(this.pontosUsados + 1, this.capacidadeNuvem);
    }
    pos.needsUpdate = true;
    cores.needsUpdate = true;
    fpos.needsUpdate = true;
    this.nuvem.geometry.setDrawRange(0, this.pontosUsados);
    this.feixes.geometry.setDrawRange(0, nf * 2);
  }

  mostrar(o: { nuvem?: boolean; feixes?: boolean; crenca?: boolean }): void {
    if (o.nuvem !== undefined) this.nuvem.visible = o.nuvem;
    if (o.feixes !== undefined) this.feixes.visible = o.feixes;
    if (o.crenca !== undefined && this.crenca) this.crenca.visible = o.crenca;
  }
}
