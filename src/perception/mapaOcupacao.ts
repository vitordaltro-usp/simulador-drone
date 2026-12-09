import { somaEscalada } from '../core/vec3';
import { GradeVoxels } from '../world/gradeVoxels';
import { percorrerRaio } from '../world/raycast';
import type { Varredura } from './lidar';

/**
 * Mapa de ocupação 3D com log-odds (Fase 6). Thrun, Burgard & Fox,
 * "Probabilistic Robotics", cap. 9.
 *
 * Cada voxel guarda L = ln(p / (1 − p)), onde p é a probabilidade de estar
 * ocupado. Começa em L = 0 (p = 0,5: não sei). Cada observação SOMA:
 *
 *   feixe passou pela célula       L += lLivre   (ln(0,4/0,6) ≈ −0,41)
 *   feixe terminou na célula       L += lOcupado (ln(0,7/0,3) ≈ +0,85)
 *
 * Somar log-odds é o mesmo que aplicar a regra de Bayes com células
 * independentes, só que sem multiplicações. L fica preso em [lMin, lMax]
 * para o mapa não ficar "teimoso" (conseguir mudar de ideia depois).
 *
 * Detalhes do modelo inverso do sensor (ADR-024):
 *   - a superfície medida cai em cima da FACE do voxel; com ruído, metade
 *     das medidas cairia na célula livre da frente. Por isso a célula
 *     "acertada" é a do ponto medido + 1/4 de voxel adiante no feixe;
 *   - feixe sem retorno (nada no alcance) só limpa: todas as células até o
 *     alcance ganham lLivre;
 *   - numa mesma varredura, cada célula é atualizada no máximo uma vez, e
 *     "ocupado" ganha de "livre". Senão, uma célula perto do drone, cruzada
 *     por dezenas de feixes, ficaria certa demais com uma varredura só;
 *   - o chão não entra no mapa: um feixe que bate no chão termina fora da
 *     grade (o +1/4 de voxel o leva para baixo de z = 0).
 *
 * O planejador recebe `grade`: a versão binária (1 = L > limiarOcupado).
 * Células desconhecidas contam como LIVRES (planejamento otimista, ADR-025):
 * o drone voa como se o que ainda não viu estivesse livre e replaneja quando
 * descobre o contrário.
 */

export interface ConfigMapaOcupacao {
  lOcupado: number;
  lLivre: number;
  lMin: number;
  lMax: number;
  /** acima disto, a célula vira parede no mapa binário */
  limiarOcupado: number;
  /** abaixo disto, a célula conta como "sei que está livre" (só para desenhar e medir) */
  limiarLivre: number;
  /**
   * quanto andar além do ponto medido para achar a célula acertada, em
   * desvios-padrão do ruído do sensor (mais 1 cm fixo), m
   */
  avancoSigmas: number;
  /** pontos abaixo desta altura (m acima do chão) são chão: não viram parede */
  alturaChao: number;
}

const logOdds = (p: number) => Math.log(p / (1 - p));

export const MAPA_OCUPACAO_PADRAO: ConfigMapaOcupacao = {
  lOcupado: logOdds(0.7),
  lLivre: logOdds(0.4),
  lMin: -2,
  lMax: 3.5,
  limiarOcupado: 0.5,
  limiarLivre: -0.3,
  avancoSigmas: 4,
  alturaChao: 0.1,
};

export type EstadoCelula = 'desconhecida' | 'livre' | 'ocupada';

/** O que mudou no mapa binário com uma varredura. */
export interface MudancaMapa {
  /** células que viraram parede */
  novasOcupadas: number[];
  /** células que deixaram de ser parede */
  liberadas: number[];
  /** células tocadas (livres ou ocupadas) nesta varredura */
  tocadas: number;
}

export class MapaOcupacao {
  /** log-odds de cada célula, mesma indexação da GradeVoxels */
  readonly L: Float32Array;
  /** mapa binário que o planejador lê (atualizado no lugar) */
  readonly grade: GradeVoxels;
  readonly config: ConfigMapaOcupacao;
  varreduras = 0;
  private readonly marcaOcupada: Uint32Array;
  private readonly marcaLivre: Uint32Array;

  constructor(molde: GradeVoxels, config: Partial<ConfigMapaOcupacao> = {}) {
    this.config = { ...MAPA_OCUPACAO_PADRAO, ...config };
    this.grade = new GradeVoxels(molde.dims, molde.resolucao, molde.origem_W);
    this.L = new Float32Array(this.grade.total);
    this.marcaOcupada = new Uint32Array(this.grade.total);
    this.marcaLivre = new Uint32Array(this.grade.total);
  }

  /** Probabilidade de ocupação da célula n. */
  probabilidade(n: number): number {
    return 1 / (1 + Math.exp(-this.L[n]!));
  }

  estado(n: number): EstadoCelula {
    const l = this.L[n]!;
    if (l > this.config.limiarOcupado) return 'ocupada';
    if (l < this.config.limiarLivre) return 'livre';
    return 'desconhecida';
  }

  limpar(): void {
    this.L.fill(0);
    this.grade.limpar();
    this.marcaOcupada.fill(0);
    this.marcaLivre.fill(0);
    this.varreduras = 0;
  }

  /** Junta uma varredura ao mapa. Devolve o que mudou no mapa binário. */
  integrar(v: Varredura): MudancaMapa {
    const c = this.config;
    const g = this.grade;
    const id = ++this.varreduras;
    const tocadas: number[] = [];
    const avanco = Math.min(0.5 * g.resolucao, c.avancoSigmas * v.ruido + 0.01);
    const zChao = g.origem_W.z + c.alturaChao;
    const n = v.direcoes_W.length;

    // 1ª passada: células acertadas (ocupado ganha de livre na mesma varredura).
    const fimLivre = new Float32Array(n);
    for (let f = 0; f < n; f++) {
      const d = v.distancias[f]!;
      if (v.tipos[f] === 'nada') {
        fimLivre[f] = v.alcance;
        continue;
      }
      fimLivre[f] = d;
      // Remoção do chão: um ponto quase na altura do chão é o chão.
      if (somaEscalada(v.origem_W, v.direcoes_W[f]!, d).z < zChao) continue;
      const p = somaEscalada(v.origem_W, v.direcoes_W[f]!, d + avanco);
      const cel = g.celulaDe(p);
      if (!g.dentro(cel.i, cel.j, cel.k)) continue; // chão ou fora do mapa
      const idx = g.indice(cel.i, cel.j, cel.k);
      if (this.marcaOcupada[idx] === id) continue;
      this.marcaOcupada[idx] = id;
      this.L[idx] = Math.min(c.lMax, this.L[idx]! + c.lOcupado);
      tocadas.push(idx);
    }

    // 2ª passada: células atravessadas pelos feixes até o ponto medido.
    for (let f = 0; f < n; f++) {
      const tFim = fimLivre[f]!;
      percorrerRaio(g, v.origem_W, v.direcoes_W[f]!, tFim, (idx, tEntrada) => {
        // a célula onde o feixe termina não é "atravessada"
        if (v.tipos[f] !== 'nada' && tEntrada + 1e-9 >= tFim) return false;
        if (this.marcaOcupada[idx] === id || this.marcaLivre[idx] === id) return true;
        this.marcaLivre[idx] = id;
        this.L[idx] = Math.max(c.lMin, this.L[idx]! + c.lLivre);
        tocadas.push(idx);
        return true;
      });
    }

    // O drone está dentro da própria célula: ela é livre, com certeza.
    const cd = g.celulaDe(v.origem_W);
    if (g.dentro(cd.i, cd.j, cd.k)) {
      const idx = g.indice(cd.i, cd.j, cd.k);
      this.L[idx] = c.lMin;
      tocadas.push(idx);
    }

    // Mapa binário: só as células tocadas podem ter mudado.
    const novasOcupadas: number[] = [];
    const liberadas: number[] = [];
    for (const idx of tocadas) {
      const ocupada = this.L[idx]! > c.limiarOcupado ? 1 : 0;
      if (ocupada === g.celulas[idx]) continue;
      g.celulas[idx] = ocupada;
      (ocupada ? novasOcupadas : liberadas).push(idx);
    }
    return { novasOcupadas, liberadas, tocadas: tocadas.length };
  }
}

/** Quão parecido o mapa construído está do mundo verdadeiro. */
export interface QualidadeMapa {
  /** células que o mapa acha que conhece (livre ou ocupada) */
  conhecidas: number;
  /** das conhecidas, quantas batem com o mundo */
  acertos: number;
  /** "superfícies": voxels do mundo com ao menos uma face livre (dá para ver) */
  superficies: number;
  /** superfícies que o mapa marcou como ocupadas */
  superficiesDescobertas: number;
  /** superfícies vizinhas de uma célula que o mapa sabe que está livre (o drone passou perto) */
  superficiesVistas: number;
  /** dessas, quantas o mapa marcou como ocupadas */
  superficiesVistasDescobertas: number;
  /** mapa diz parede, mundo diz livre */
  falsasParedes: number;
  /** mapa diz livre (com certeza), mundo diz parede: o erro perigoso */
  falsosLivres: number;
}

export function qualidadeMapa(mapa: MapaOcupacao, mundo: GradeVoxels): QualidadeMapa {
  const g = mapa.grade;
  const { nx, ny, nz } = g.dims;
  const q: QualidadeMapa = {
    conhecidas: 0,
    acertos: 0,
    superficies: 0,
    superficiesDescobertas: 0,
    superficiesVistas: 0,
    superficiesVistasDescobertas: 0,
    falsasParedes: 0,
    falsosLivres: 0,
  };
  const VIZ = [
    [1, 0, 0],
    [-1, 0, 0],
    [0, 1, 0],
    [0, -1, 0],
    [0, 0, 1],
    [0, 0, -1],
  ] as const;
  for (let k = 0; k < nz; k++)
    for (let j = 0; j < ny; j++)
      for (let i = 0; i < nx; i++) {
        const idx = g.indice(i, j, k);
        const real = mundo.celulas[idx] === 1;
        const e = mapa.estado(idx);
        if (e !== 'desconhecida') {
          q.conhecidas++;
          if ((e === 'ocupada') === real) q.acertos++;
          else if (e === 'ocupada') q.falsasParedes++;
          else q.falsosLivres++;
        }
        if (!real) continue;
        const superficie = VIZ.some(
          ([di, dj, dk]) =>
            mundo.dentro(i + di, j + dj, k + dk) && !mundo.ocupado(i + di, j + dj, k + dk),
        );
        if (!superficie) continue;
        q.superficies++;
        if (e === 'ocupada') q.superficiesDescobertas++;
        const vista = VIZ.some(
          ([di, dj, dk]) =>
            g.dentro(i + di, j + dj, k + dk) &&
            mapa.estado(g.indice(i + di, j + dj, k + dk)) === 'livre',
        );
        if (!vista) continue;
        q.superficiesVistas++;
        if (e === 'ocupada') q.superficiesVistasDescobertas++;
      }
  return q;
}
