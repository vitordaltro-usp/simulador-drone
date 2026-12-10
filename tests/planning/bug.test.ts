import { describe, expect, it } from 'vitest';
import { norma, vec3 } from '../../src/core/vec3';
import { livreNaDirecao, PilotoBug } from '../../src/planning/bug';

/** Parede reta em x = xParede, de y = −5 a 5, amostrada a cada 5 cm. */
const parede = (xParede: number) =>
  Array.from({ length: 201 }, (_, n) => ({ x: xParede, y: -5 + n * 0.05 }));

describe('Bug de bússola', () => {
  it('distância livre num corredor', () => {
    expect(livreNaDirecao({ x: 0, y: 0 }, { x: 1, y: 0 }, parede(2), 0.3)).toBeCloseTo(2, 6);
    expect(livreNaDirecao({ x: 0, y: 0 }, { x: -1, y: 0 }, parede(2), 0.3)).toBe(Infinity);
  });

  it('caminho livre: vai na direção do destino, na horizontal', () => {
    const b = new PilotoBug();
    const v = b.decidir(vec3(0, 0, 1), vec3(0.6, 0.8, 0.3), []);
    expect(b.estado).toBe('rumo');
    expect(v.z).toBe(0);
    expect(norma(v)).toBeCloseTo(1, 9);
    expect(v.y / v.x).toBeCloseTo(0.8 / 0.6, 9);
  });

  it('parede à frente: contorna com a parede à direita', () => {
    const b = new PilotoBug();
    // destino a leste, parede a 0,6 m (na distância de referência)
    const v = b.decidir(vec3(0, 0, 1), vec3(1, 0, 0), parede(0.6));
    expect(b.estado).toBe('contorno');
    // parede a leste, à direita de quem vai para o norte
    expect(v.y).toBeGreaterThan(0.99);
  });

  it('corrige a distância até a parede', () => {
    const perto = new PilotoBug().decidir(vec3(0, 0, 1), vec3(1, 0, 0), parede(0.3));
    const longe = new PilotoBug().decidir(vec3(0, 0, 1), vec3(1, 0, 0), parede(0.75));
    expect(perto.x).toBeLessThan(0); // afasta
    expect(longe.x).toBeGreaterThan(0); // aproxima
  });

  it('sai do contorno quando a direção do destino fica livre e aponta para longe da parede', () => {
    const b = new PilotoBug();
    b.decidir(vec3(0, 0, 1), vec3(1, 0, 0), parede(0.6));
    expect(b.estado).toBe('contorno');
    // andou 1 m ao longo da parede; agora o destino está a oeste (para longe dela)
    b.decidir(vec3(0, 1, 1), vec3(-1, 0, 0), parede(0.6));
    expect(b.estado).toBe('rumo');
  });
});
