/**
 * Vetores 3D (decisão D2: biblioteca própria e pequena).
 *
 * Objetos imutáveis `{ x, y, z }` e funções puras: cada operação devolve um
 * vetor novo e nunca altera os argumentos. É mais lento que arrays mutáveis,
 * mas a 500 Hz com um drone isso não importa, e o código fica parecido com a
 * matemática do papel.
 *
 * O vetor não sabe em que referencial está; isso vai no nome da variável
 * (`vel_W`, `omega_B`), como manda docs/convencoes.md.
 */
export interface Vec3 {
  readonly x: number;
  readonly y: number;
  readonly z: number;
}

export const vec3 = (x: number, y: number, z: number): Vec3 => ({ x, y, z });

export const ZERO: Vec3 = vec3(0, 0, 0);
export const EX: Vec3 = vec3(1, 0, 0);
export const EY: Vec3 = vec3(0, 1, 0);
export const EZ: Vec3 = vec3(0, 0, 1);

export const soma = (a: Vec3, b: Vec3): Vec3 => vec3(a.x + b.x, a.y + b.y, a.z + b.z);

export const sub = (a: Vec3, b: Vec3): Vec3 => vec3(a.x - b.x, a.y - b.y, a.z - b.z);

export const escala = (a: Vec3, k: number): Vec3 => vec3(a.x * k, a.y * k, a.z * k);

/** a + k·b, a operação mais comum de um integrador. */
export const somaEscalada = (a: Vec3, b: Vec3, k: number): Vec3 =>
  vec3(a.x + b.x * k, a.y + b.y * k, a.z + b.z * k);

/** Produto componente a componente (útil para inércia diagonal e ganhos por eixo). */
export const hadamard = (a: Vec3, b: Vec3): Vec3 => vec3(a.x * b.x, a.y * b.y, a.z * b.z);

/** Divisão componente a componente. */
export const divComp = (a: Vec3, b: Vec3): Vec3 => vec3(a.x / b.x, a.y / b.y, a.z / b.z);

export const dot = (a: Vec3, b: Vec3): number => a.x * b.x + a.y * b.y + a.z * b.z;

/** Produto vetorial, regra da mão direita: x × y = z. */
export const cross = (a: Vec3, b: Vec3): Vec3 =>
  vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);

export const norma = (a: Vec3): number => Math.hypot(a.x, a.y, a.z);

/** Vetor unitário na mesma direção; devolve `reserva` se a norma for ~0. */
export function normalizar(a: Vec3, reserva: Vec3 = EZ): Vec3 {
  const n = norma(a);
  return n < 1e-12 ? reserva : escala(a, 1 / n);
}

/** Limita a norma do vetor a `max`, mantendo a direção. */
export function limitarNorma(a: Vec3, max: number): Vec3 {
  const n = norma(a);
  return n > max ? escala(a, max / n) : a;
}

/** Satura cada componente em [-lim, lim]. */
export const saturarComp = (a: Vec3, lim: Vec3): Vec3 =>
  vec3(
    Math.min(lim.x, Math.max(-lim.x, a.x)),
    Math.min(lim.y, Math.max(-lim.y, a.y)),
    Math.min(lim.z, Math.max(-lim.z, a.z)),
  );

export const distancia = (a: Vec3, b: Vec3): number => norma(sub(a, b));
