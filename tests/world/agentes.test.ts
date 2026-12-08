import { describe, expect, it } from 'vitest';
import { distancia, norma, vec3 } from '../../src/core/vec3';
import { segmentoLivre } from '../../src/planning/linhaDeVisada';
import { capsulaDe, DIFICULDADES, FORMAS, gerarAgentes } from '../../src/world/agentes';
import { cenarioLabirinto, cenarioVazio } from '../../src/world/cenario';
import {
  distanciaCaixaCapsula,
  distanciaPontoCapsula,
  pontoNoEixo,
  type CapsulaVertical,
} from '../../src/world/geometria';

describe('cápsula vertical', () => {
  const c: CapsulaVertical = { base_W: vec3(0, 0, 1), altura: 2, raio: 0.5 };

  it('distância do ponto: ao lado, em cima, embaixo e dentro', () => {
    expect(distanciaPontoCapsula(vec3(2, 0, 2), c)).toBeCloseTo(1.5, 12); // ao lado do eixo
    expect(distanciaPontoCapsula(vec3(0, 0, 4), c)).toBeCloseTo(0.5, 12); // acima do topo (z = 3)
    expect(distanciaPontoCapsula(vec3(3, 4, 1), c)).toBeCloseTo(4.5, 12); // na altura da base
    expect(distanciaPontoCapsula(vec3(0.1, 0, 2), c)).toBeCloseTo(-0.4, 12); // dentro
    expect(pontoNoEixo(vec3(5, 5, 10), c)).toEqual(vec3(0, 0, 3));
  });

  it('distância da caixa: horizontal, vertical e diagonal', () => {
    const caixa = (x: number, z: number) => ({
      min: vec3(x, -0.5, z),
      max: vec3(x + 1, 0.5, z + 1),
    });
    expect(distanciaCaixaCapsula(caixa(2, 1.5), c)).toBeCloseTo(1.5, 12);
    expect(distanciaCaixaCapsula(caixa(-0.5, 4), c)).toBeCloseTo(0.5, 12);
    expect(distanciaCaixaCapsula(caixa(3, 4), c)).toBeCloseTo(Math.hypot(3, 1) - 0.5, 12);
    expect(distanciaCaixaCapsula(caixa(-0.5, 1.5), c)).toBeLessThan(0); // eixo atravessa a caixa
  });

  it('pessoa: pés no chão e cabeça a 1,70 m', () => {
    const p = capsulaDe('pessoa', vec3(1, 2, 0));
    expect(p.base_W.z - p.raio).toBeCloseTo(0, 12);
    expect(p.base_W.z + p.altura + p.raio).toBeCloseTo(FORMAS.pessoa.alturaTotal, 12);
  });
});

describe('agentes (D9: waypoints aleatórios com seed)', () => {
  it('mesma seed, mesmo movimento; seed diferente, outro movimento', () => {
    const rodar = (seed: number) => {
      const c = cenarioLabirinto();
      const ag = gerarAgentes(c, DIFICULDADES.medio, seed, c.mundo.centro(c.largada));
      for (let n = 0; n < 1000; n++) ag.passo(0.01);
      return ag.lista.map((a) => a.pos_W);
    };
    expect(rodar(3)).toEqual(rodar(3));
    expect(rodar(3)).not.toEqual(rodar(4));
  });

  it('cria a quantidade do nível, longe do drone, e nunca atravessa paredes', () => {
    const c = cenarioLabirinto();
    const drone = c.mundo.centro(c.largada);
    const dif = DIFICULDADES.dificil;
    const ag = gerarAgentes(c, dif, 11, drone);
    expect(ag.lista.filter((a) => a.tipo === 'passaro')).toHaveLength(dif.passaros);
    expect(ag.lista.filter((a) => a.tipo === 'pessoa')).toHaveLength(dif.pessoas);
    for (const a of ag.lista) expect(distancia(a.pos_W, drone)).toBeGreaterThan(2.4);
    for (let n = 0; n < 3000; n++) {
      const antes = ag.lista.map((a) => a.pos_W);
      ag.passo(0.01);
      ag.lista.forEach((a, i) => {
        const r = FORMAS[a.tipo].raio;
        // pássaro: o caminho do passo não toca parede; pessoa: anda no chão
        if (a.tipo === 'passaro')
          expect(segmentoLivre(c.mundo, r, antes[i]!, a.pos_W, false)).toBe(true);
        else expect(a.pos_W.z).toBe(0);
        expect(norma(a.vel_W)).toBeLessThanOrEqual(
          (a.tipo === 'passaro' ? dif.velPassaro[1] : dif.velPessoa[1]) + 1e-9,
        );
      });
    }
  });

  it('não para em cima da chegada (zona protegida)', () => {
    const c = cenarioVazio();
    const chegada = c.mundo.centro(c.chegada);
    const ag = gerarAgentes(c, DIFICULDADES.dificil, 2, c.mundo.centro(c.largada));
    for (let n = 0; n < 5000; n++) {
      ag.passo(0.01);
      for (const a of ag.lista) {
        if (a.destino_W && a.tipo === 'pessoa')
          expect(Math.hypot(a.destino_W.x - chegada.x, a.destino_W.y - chegada.y)).toBeGreaterThan(
            1.19,
          );
      }
    }
    expect(ag.lista.length).toBeGreaterThan(0);
    expect(vec3(0, 0, 0)).toEqual(vec3(0, 0, 0));
  });
});
