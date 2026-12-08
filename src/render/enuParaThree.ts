/**
 * Conversão de referenciais: mundo ENU (z para cima) → Three.js (y para cima).
 *
 * Esta é a ÚNICA ponte entre as convenções do núcleo e as do Three.js
 * (ver docs/convencoes.md). Nada fora de src/render deve conhecer o "y para cima".
 *
 *   Three.x =  ENU.x  (leste)
 *   Three.y =  ENU.z  (cima)
 *   Three.z = -ENU.y  (norte aponta para -z no Three.js)
 *
 * É uma rotação própria (det = +1) de -90° em torno de x, então quatérnios se
 * convertem aplicando a mesma troca de eixos na parte vetorial.
 */

/** Vetor 3D em ENU, em metros (ou qualquer grandeza vetorial no mundo). */
export interface Vec3ENU {
  x: number;
  y: number;
  z: number;
}

/** Quatérnio de Hamilton (w, x, y, z), corpo → mundo ENU. */
export interface QuatENU {
  w: number;
  x: number;
  y: number;
  z: number;
}

/** Componentes no referencial do Three.js, prontas para `Vector3.set(x, y, z)`. */
export type Vec3Three = readonly [x: number, y: number, z: number];

/** Componentes no Three.js na ordem de `Quaternion.set(x, y, z, w)`. */
export type QuatThree = readonly [x: number, y: number, z: number, w: number];

export function posicaoEnuParaThree(v: Vec3ENU): Vec3Three {
  return [v.x, v.z, -v.y];
}

export function quaternioEnuParaThree(q: QuatENU): QuatThree {
  return [q.x, q.z, -q.y, q.w];
}

/**
 * Rotação que leva o referencial ENU ao do Three.js: -90° em torno de x,
 * no formato `Quaternion.set(x, y, z, w)`. Útil para um grupo-raiz cujos
 * filhos são descritos diretamente em ENU.
 */
export const ROTACAO_ENU_PARA_THREE: QuatThree = [-Math.SQRT1_2, 0, 0, Math.SQRT1_2];

/** Inversa de posicaoEnuParaThree: componentes do Three.js → ENU. */
export function posicaoThreeParaEnu(x: number, y: number, z: number): Vec3ENU {
  return { x, y: -z, z: y };
}
