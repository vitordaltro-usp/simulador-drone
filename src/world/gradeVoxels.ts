import { vec3, type Vec3 } from '../core/vec3';

/**
 * Grade de voxels: o mundo dividido em cubos de lado `resolucao`, cada um
 * livre (0) ou ocupado (1). É o formato do mundo "verdadeiro" (src/world) e
 * também do mapa de crença que o planejador lê.
 *
 * Indexação: a célula (i, j, k) ocupa a caixa
 *   [origem + (i, j, k)·res,  origem + (i+1, j+1, k+1)·res]
 * em ENU. i cresce para leste (x), j para norte (y), k para cima (z).
 * Por padrão a origem fica no chão (z = 0) e o mapa é centrado em x = y = 0.
 *
 * Os dados ficam num único Uint8Array, com i variando mais rápido:
 *   indice = i + nx·(j + ny·k)
 */

export interface Indice3 {
  readonly i: number;
  readonly j: number;
  readonly k: number;
}

export const ind3 = (i: number, j: number, k: number): Indice3 => ({ i, j, k });

export const mesmaCelula = (a: Indice3, b: Indice3): boolean =>
  a.i === b.i && a.j === b.j && a.k === b.k;

export interface Dimensoes {
  readonly nx: number;
  readonly ny: number;
  readonly nz: number;
}

/** Caixa alinhada aos eixos, em ENU. */
export interface Caixa {
  readonly min: Vec3;
  readonly max: Vec3;
}

export class GradeVoxels {
  readonly celulas: Uint8Array;
  readonly origem_W: Vec3;

  constructor(
    readonly dims: Dimensoes,
    /** lado de cada voxel, m */
    readonly resolucao: number,
    /** canto mínimo da célula (0, 0, 0); padrão: mapa centrado em x = y = 0, chão em z = 0 */
    origem_W?: Vec3,
  ) {
    if (!(resolucao > 0)) throw new Error('resolução deve ser positiva');
    if (![dims.nx, dims.ny, dims.nz].every((n) => Number.isInteger(n) && n > 0)) {
      throw new Error('dimensões devem ser inteiros positivos');
    }
    this.origem_W = origem_W ?? vec3((-dims.nx * resolucao) / 2, (-dims.ny * resolucao) / 2, 0);
    this.celulas = new Uint8Array(dims.nx * dims.ny * dims.nz);
  }

  get total(): number {
    return this.celulas.length;
  }

  dentro(i: number, j: number, k: number): boolean {
    const { nx, ny, nz } = this.dims;
    return i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz;
  }

  /** Índice linear da célula. Não confere limites: use `dentro` antes. */
  indice(i: number, j: number, k: number): number {
    return i + this.dims.nx * (j + this.dims.ny * k);
  }

  /** Inverso de `indice`. */
  celulaDoIndice(n: number): Indice3 {
    const { nx, ny } = this.dims;
    const i = n % nx;
    const j = Math.floor(n / nx) % ny;
    const k = Math.floor(n / (nx * ny));
    return { i, j, k };
  }

  /** Fora da grade conta como livre; quem precisar de "fora = parede" confere `dentro`. */
  ocupado(i: number, j: number, k: number): boolean {
    return this.dentro(i, j, k) && this.celulas[this.indice(i, j, k)] === 1;
  }

  definir(i: number, j: number, k: number, ocupado: boolean): void {
    if (this.dentro(i, j, k)) this.celulas[this.indice(i, j, k)] = ocupado ? 1 : 0;
  }

  limpar(): void {
    this.celulas.fill(0);
  }

  /** Célula que contém o ponto (pode estar fora da grade). */
  celulaDe(p_W: Vec3): Indice3 {
    const r = this.resolucao;
    const o = this.origem_W;
    return {
      i: Math.floor((p_W.x - o.x) / r),
      j: Math.floor((p_W.y - o.y) / r),
      k: Math.floor((p_W.z - o.z) / r),
    };
  }

  centro(c: Indice3): Vec3 {
    const r = this.resolucao;
    const o = this.origem_W;
    return vec3(o.x + (c.i + 0.5) * r, o.y + (c.j + 0.5) * r, o.z + (c.k + 0.5) * r);
  }

  caixa(c: Indice3): Caixa {
    const r = this.resolucao;
    const o = this.origem_W;
    const min = vec3(o.x + c.i * r, o.y + c.j * r, o.z + c.k * r);
    return { min, max: vec3(min.x + r, min.y + r, min.z + r) };
  }

  /** Caixa da grade inteira. */
  get limites(): Caixa {
    const o = this.origem_W;
    const r = this.resolucao;
    const { nx, ny, nz } = this.dims;
    return { min: o, max: vec3(o.x + nx * r, o.y + ny * r, o.z + nz * r) };
  }

  /** Lista das células ocupadas, na ordem do índice linear. */
  ocupadas(): Indice3[] {
    const lista: Indice3[] = [];
    for (let n = 0; n < this.celulas.length; n++) {
      if (this.celulas[n] === 1) lista.push(this.celulaDoIndice(n));
    }
    return lista;
  }

  contarOcupadas(): number {
    let n = 0;
    for (const c of this.celulas) n += c;
    return n;
  }

  clonar(): GradeVoxels {
    const g = new GradeVoxels(this.dims, this.resolucao, this.origem_W);
    g.celulas.set(this.celulas);
    return g;
  }

  /** Copia as células de outra grade de mesmo tamanho (ex.: mundo → mapa de crença). */
  copiarDe(outra: GradeVoxels): void {
    if (outra.celulas.length !== this.celulas.length)
      throw new Error('grades de tamanhos diferentes');
    this.celulas.set(outra.celulas);
  }
}

/**
 * Nova grade com outra resolução cobrindo a mesma região: uma célula nova fica
 * ocupada se o seu centro cai dentro de uma célula ocupada da grade antiga.
 */
export function reamostrar(g: GradeVoxels, novaResolucao: number): GradeVoxels {
  const lim = g.limites;
  const dims = {
    nx: Math.max(1, Math.round((lim.max.x - lim.min.x) / novaResolucao)),
    ny: Math.max(1, Math.round((lim.max.y - lim.min.y) / novaResolucao)),
    nz: Math.max(1, Math.round((lim.max.z - lim.min.z) / novaResolucao)),
  };
  const nova = new GradeVoxels(dims, novaResolucao, g.origem_W);
  for (let k = 0; k < dims.nz; k++) {
    for (let j = 0; j < dims.ny; j++) {
      for (let i = 0; i < dims.nx; i++) {
        const c = g.celulaDe(nova.centro({ i, j, k }));
        if (g.ocupado(c.i, c.j, c.k)) nova.definir(i, j, k, true);
      }
    }
  }
  return nova;
}
