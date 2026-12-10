import { criarRng } from '../core/rng';
import { vec3 } from '../core/vec3';
import { GradeVoxels, ind3, type Indice3 } from './gradeVoxels';

/**
 * Cenário = mundo de voxels + largada + chegada. Salva e carrega em JSON.
 *
 * Formato (versão 1):
 * {
 *   "formato": "simulador-drone/cenario", "versao": 1,
 *   "nome": "Labirinto",
 *   "resolucao": 0.5,                 // m
 *   "dims": [20, 20, 6],              // nx, ny, nz
 *   "origem": [-5, -5, 0],            // canto mínimo da célula (0,0,0), m, ENU
 *   "largada": [1, 18, 1],            // célula (i, j, k)
 *   "chegada": [18, 2, 1],
 *   "blocos": [[0, 0, 0], ...]        // células ocupadas
 * }
 */

export interface Cenario {
  nome: string;
  mundo: GradeVoxels;
  largada: Indice3;
  chegada: Indice3;
}

export const FORMATO_CENARIO = 'simulador-drone/cenario';

type Tripla = [number, number, number];

export interface CenarioJSON {
  formato: typeof FORMATO_CENARIO;
  versao: 1;
  nome: string;
  resolucao: number;
  dims: Tripla;
  origem: Tripla;
  largada: Tripla;
  chegada: Tripla;
  blocos: Tripla[];
}

const tripla = (c: Indice3): Tripla => [c.i, c.j, c.k];

export function cenarioParaJSON(c: Cenario): CenarioJSON {
  const m = c.mundo;
  return {
    formato: FORMATO_CENARIO,
    versao: 1,
    nome: c.nome,
    resolucao: m.resolucao,
    dims: [m.dims.nx, m.dims.ny, m.dims.nz],
    origem: [m.origem_W.x, m.origem_W.y, m.origem_W.z],
    largada: tripla(c.largada),
    chegada: tripla(c.chegada),
    blocos: m.ocupadas().map(tripla),
  };
}

function lerTripla(v: unknown, campo: string, inteiro: boolean): Tripla {
  if (
    !Array.isArray(v) ||
    v.length !== 3 ||
    !v.every(
      (x) => typeof x === 'number' && Number.isFinite(x) && (!inteiro || Number.isInteger(x)),
    )
  ) {
    throw new Error(`campo "${campo}" deve ser uma lista de 3 ${inteiro ? 'inteiros' : 'números'}`);
  }
  return v as Tripla;
}

/** Lê um cenário de um objeto JSON (já com JSON.parse). Lança Error com mensagem clara. */
export function cenarioDeJSON(dado: unknown): Cenario {
  if (typeof dado !== 'object' || dado === null) throw new Error('o arquivo não é um objeto JSON');
  const o = dado as Record<string, unknown>;
  if (o['formato'] !== FORMATO_CENARIO) throw new Error('não é um cenário do simulador-drone');
  if (o['versao'] !== 1) throw new Error(`versão ${String(o['versao'])} não suportada`);
  const res = o['resolucao'];
  if (typeof res !== 'number' || !(res > 0)) throw new Error('resolução inválida');
  const [nx, ny, nz] = lerTripla(o['dims'], 'dims', true);
  if (nx * ny * nz > 2_000_000) throw new Error('grade grande demais (máx. 2 milhões de células)');
  const [ox, oy, oz] = lerTripla(o['origem'], 'origem', false);
  const mundo = new GradeVoxels({ nx, ny, nz }, res, vec3(ox, oy, oz));
  const blocos = o['blocos'];
  if (!Array.isArray(blocos)) throw new Error('campo "blocos" deve ser uma lista');
  for (const b of blocos) {
    const [i, j, k] = lerTripla(b, 'blocos', true);
    if (!mundo.dentro(i, j, k)) throw new Error(`bloco (${i}, ${j}, ${k}) fora da grade`);
    mundo.definir(i, j, k, true);
  }
  const celula = (campo: string): Indice3 => {
    const [i, j, k] = lerTripla(o[campo], campo, true);
    if (!mundo.dentro(i, j, k)) throw new Error(`${campo} fora da grade`);
    return ind3(i, j, k);
  };
  return {
    nome: typeof o['nome'] === 'string' ? o['nome'] : 'sem nome',
    mundo,
    largada: celula('largada'),
    chegada: celula('chegada'),
  };
}

// ---------------------------------------------------------- cenários prontos

/** Todos os prontos: 10 m × 10 m × 3 m, voxel de 0,5 m. */
const RES = 0.5;
const DIMS = { nx: 20, ny: 20, nz: 6 };

function bloco(
  g: GradeVoxels,
  [i0, i1]: [number, number],
  [j0, j1]: [number, number],
  [k0, k1]: [number, number],
  ocupado = true,
): void {
  for (let k = k0; k <= k1; k++)
    for (let j = j0; j <= j1; j++) for (let i = i0; i <= i1; i++) g.definir(i, j, k, ocupado);
}

export function cenarioVazio(): Cenario {
  return {
    nome: 'Vazio',
    mundo: new GradeVoxels(DIMS, RES),
    largada: ind3(3, 10, 1),
    chegada: ind3(16, 10, 1),
  };
}

/** Uma parede com uma passagem estreita num canto. */
export function cenarioParede(): Cenario {
  const g = new GradeVoxels(DIMS, RES);
  bloco(g, [9, 10], [0, 19], [0, 5]);
  bloco(g, [9, 10], [2, 3], [0, 5], false); // passagem de 1 m
  return {
    nome: 'Parede com passagem',
    mundo: g,
    largada: ind3(3, 15, 1),
    chegada: ind3(16, 15, 1),
  };
}

/** Parede do chão ao teto com uma janela de 1 m × 1 m no alto: obriga a subir. */
export function cenarioJanela(): Cenario {
  const g = new GradeVoxels(DIMS, RES);
  bloco(g, [9, 10], [0, 19], [0, 5]);
  bloco(g, [9, 10], [9, 10], [3, 4], false);
  return { nome: 'Janela no alto', mundo: g, largada: ind3(3, 4, 1), chegada: ind3(16, 16, 1) };
}

// Linha de cima = norte (j = 19). '#' parede do chão ao teto, 'S' largada, 'C' chegada.
const LABIRINTO = [
  '####################',
  '#S.....#...........#',
  '#......#...........#',
  '#..##..#..######...#',
  '#..##..#..#....#...#',
  '#..##.....#....#...#',
  '#..##.....#..###...#',
  '#..#####..#........#',
  '#......#..#........#',
  '#......#..######..##',
  '####...#.......#...#',
  '#......#.......#...#',
  '#..#########...#...#',
  '#..#.......#...#...#',
  '#..#.......#.......#',
  '#..#...#...#.......#',
  '#......#...#####...#',
  '#......#.......#..C#',
  '#......#.......#...#',
  '####################',
];

/** Monta um cenário a partir de uma planta em texto (paredes do chão ao teto). */
export function cenarioDePlanta(nome: string, planta: readonly string[], kVoo = 1): Cenario {
  const ny = planta.length;
  const nx = planta[0]?.length ?? 0;
  const g = new GradeVoxels({ nx, ny, nz: DIMS.nz }, RES);
  let largada = ind3(0, 0, kVoo);
  let chegada = ind3(0, 0, kVoo);
  planta.forEach((linha, r) => {
    const j = ny - 1 - r;
    [...linha].forEach((ch, i) => {
      if (ch === '#') bloco(g, [i, i], [j, j], [0, DIMS.nz - 1]);
      if (ch === 'S') largada = ind3(i, j, kVoo);
      if (ch === 'C') chegada = ind3(i, j, kVoo);
    });
  });
  return { nome, mundo: g, largada, chegada };
}

export const cenarioLabirinto = (): Cenario => cenarioDePlanta('Labirinto', LABIRINTO);

/** Colunas de alturas variadas, sorteadas com seed (sempre o mesmo "bosque"). */
export function cenarioFloresta(seed = 7): Cenario {
  const g = new GradeVoxels(DIMS, RES);
  const rng = criarRng(seed);
  const largada = ind3(2, 2, 1);
  const chegada = ind3(17, 17, 1);
  for (let n = 0; n < 45; n++) {
    const i = 1 + Math.floor(rng() * 18);
    const j = 1 + Math.floor(rng() * 18);
    const altura = 2 + Math.floor(rng() * (DIMS.nz - 1)); // 2 a 6 blocos
    const perto = (c: Indice3) => Math.abs(c.i - i) <= 1 && Math.abs(c.j - j) <= 1;
    if (perto(largada) || perto(chegada)) continue;
    bloco(g, [i, i], [j, j], [0, altura - 1]);
  }
  return { nome: 'Floresta de colunas', mundo: g, largada, chegada };
}

// Cenários da fase extra (só a direção do destino). O destino fica "atrás"
// de uma parede na linha reta da largada: ir direto na direção não basta.
const BECO_EM_U = [
  '####################',
  '#.........C........#',
  '#..................#',
  '#..................#',
  '#..................#',
  '#...############...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#...#..........#...#',
  '#..................#',
  '#..................#',
  '#..................#',
  '#.........S........#',
  '#..................#',
  '####################',
];

const SALA_PORTA_NOS_FUNDOS = [
  '####################',
  '#..................#',
  '#..................#',
  '#..................#',
  '#..................#',
  '#..................#',
  '#....####..####....#',
  '#....#........#....#',
  '#....#........#....#',
  '#....#........#....#',
  '#....#........#....#',
  '#....#...C....#....#',
  '#....##########....#',
  '#..................#',
  '#..................#',
  '#..................#',
  '#.........S........#',
  '#..................#',
  '#..................#',
  '####################',
];

export const cenarioBecoEmU = (): Cenario => cenarioDePlanta('Beco em U', BECO_EM_U);
export const cenarioSalaFundos = (): Cenario =>
  cenarioDePlanta('Sala com porta nos fundos', SALA_PORTA_NOS_FUNDOS);

/** Cenários da fase extra: os prontos + dois em que a linha reta engana. */
export const CENARIOS_DIRECAO: Record<string, () => Cenario> = {
  'Beco em U': cenarioBecoEmU,
  'Sala com porta nos fundos': cenarioSalaFundos,
  Labirinto: cenarioLabirinto,
  'Parede com passagem': cenarioParede,
  'Janela no alto': cenarioJanela,
  'Floresta de colunas': () => cenarioFloresta(),
  Vazio: cenarioVazio,
};

export const CENARIOS_PRONTOS: Record<string, () => Cenario> = {
  Labirinto: cenarioLabirinto,
  'Parede com passagem': cenarioParede,
  'Janela no alto': cenarioJanela,
  'Floresta de colunas': () => cenarioFloresta(),
  Vazio: cenarioVazio,
};
