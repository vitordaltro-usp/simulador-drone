import { describe, expect, it } from 'vitest';
import { Quaternion, Vector3 } from 'three';
import {
  ROTACAO_ENU_PARA_THREE,
  posicaoEnuParaThree,
  posicaoThreeParaEnu,
  quaternioEnuParaThree,
} from '../../src/render/enuParaThree';

const rotRaiz = new Quaternion(...ROTACAO_ENU_PARA_THREE);

function viaRaiz(x: number, y: number, z: number): Vector3 {
  return new Vector3(x, y, z).applyQuaternion(rotRaiz);
}

describe('ENU → Three.js', () => {
  it('leva os eixos ENU aos eixos esperados do Three.js', () => {
    expect(posicaoEnuParaThree({ x: 1, y: 0, z: 0 })).toEqual([1, 0, -0]); // leste → +x
    expect(posicaoEnuParaThree({ x: 0, y: 1, z: 0 })).toEqual([0, 0, -1]); // norte → -z
    expect(posicaoEnuParaThree({ x: 0, y: 0, z: 1 })).toEqual([0, 1, -0]); // cima → +y
  });

  it('Three → ENU desfaz ENU → Three', () => {
    const p = { x: 1.5, y: -2, z: 3.25 };
    expect(posicaoThreeParaEnu(...posicaoEnuParaThree(p))).toEqual(p);
  });

  it('a rotação do grupo-raiz bate com a conversão de posição', () => {
    const p = { x: 1.5, y: -2, z: 3.25 };
    const esperado = viaRaiz(p.x, p.y, p.z);
    const [x, y, z] = posicaoEnuParaThree(p);
    expect(x).toBeCloseTo(esperado.x, 12);
    expect(y).toBeCloseTo(esperado.y, 12);
    expect(z).toBeCloseTo(esperado.z, 12);
  });

  it('o quatérnio convertido gira vetores como o original, visto no Three.js', () => {
    // 90° de guinada (yaw) em ENU: o nariz (x do corpo) passa a apontar para o norte.
    const s = Math.SQRT1_2;
    const qEnu = { w: s, x: 0, y: 0, z: s };
    const qThree = new Quaternion(...quaternioEnuParaThree(qEnu));

    const narizThree = new Vector3(...posicaoEnuParaThree({ x: 1, y: 0, z: 0 }));
    narizThree.applyQuaternion(qThree);

    const norteThree = new Vector3(...posicaoEnuParaThree({ x: 0, y: 1, z: 0 }));
    expect(narizThree.distanceTo(norteThree)).toBeLessThan(1e-12);
  });

  it('preserva a norma do quatérnio', () => {
    const q = { w: 0.5, x: 0.5, y: -0.5, z: 0.5 };
    const [x, y, z, w] = quaternioEnuParaThree(q);
    expect(Math.hypot(w, x, y, z)).toBeCloseTo(1, 15);
  });
});
