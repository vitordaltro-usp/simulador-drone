import {
  BufferGeometry,
  Color,
  Float32BufferAttribute,
  Group,
  Line,
  LineBasicMaterial,
  Mesh,
  MeshStandardMaterial,
  SphereGeometry,
  type Object3D,
} from 'three';
import type { Vec3ENU } from './enuParaThree';

/**
 * Desenho da trajetória suave (Fase 4), dentro do grupo `mundoENU`:
 *   linha colorida pela velocidade (azul = devagar, amarelo, vermelho = vMax)
 *   bolinhas brancas nos waypoints que a correção de colisão inseriu
 */
export class TrajetoriaVisual {
  readonly raiz = new Group();

  limpar(): void {
    for (const o of [...this.raiz.children]) {
      o.removeFromParent();
      o.traverse((x: Object3D) => (x as Mesh).geometry?.dispose());
    }
  }

  /**
   * @param pontos   amostras da trajetória
   * @param vel      velocidade em cada amostra, m/s
   * @param vMax     velocidade que vira vermelho
   * @param extras   waypoints inseridos pela correção
   */
  definir(
    pontos: readonly Vec3ENU[],
    vel: readonly number[],
    vMax: number,
    extras: readonly Vec3ENU[],
  ): void {
    this.limpar();
    if (pontos.length < 2) return;
    const pos: number[] = [];
    const cores: number[] = [];
    const c = new Color();
    pontos.forEach((p, i) => {
      pos.push(p.x, p.y, p.z);
      // matiz de 0,62 (azul) a 0 (vermelho)
      const f = Math.min(1, (vel[i] ?? 0) / vMax);
      c.setHSL(0.62 * (1 - f), 0.9, 0.55);
      cores.push(c.r, c.g, c.b);
    });
    const geo = new BufferGeometry();
    geo.setAttribute('position', new Float32BufferAttribute(pos, 3));
    geo.setAttribute('color', new Float32BufferAttribute(cores, 3));
    this.raiz.add(new Line(geo, new LineBasicMaterial({ vertexColors: true })));

    const esfera = new SphereGeometry(0.04, 10, 8);
    const mat = new MeshStandardMaterial({ color: 0xffffff });
    for (const p of extras) {
      const m = new Mesh(esfera, mat);
      m.position.set(p.x, p.y, p.z);
      this.raiz.add(m);
    }
  }
}
