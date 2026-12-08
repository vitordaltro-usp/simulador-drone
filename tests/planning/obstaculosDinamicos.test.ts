import { describe, expect, it } from 'vitest';
import { norma, vec3, ZERO, type Vec3 } from '../../src/core/vec3';
import type { ObstaculoRastreado } from '../../src/perception/rastreador';
import {
  desvioReativo,
  desvioSeguro,
  marcarObstaculos,
  pontoDeMaiorAproximacao,
  primeiroConflito,
} from '../../src/planning/obstaculosDinamicos';
import { planejar } from '../../src/planning/planejador';
import { GradeVoxels, ind3 } from '../../src/world/gradeVoxels';

const ob = (
  id: number,
  pos: [number, number, number],
  vel: [number, number, number],
  tipo: 'passaro' | 'pessoa' = 'passaro',
): ObstaculoRastreado => ({
  id,
  tipo,
  pos_W: vec3(...pos),
  vel_W: vec3(...vel),
  tempo: 0,
  medidas: 5,
});

describe('marcação do rastro futuro', () => {
  const grade = () => new GradeVoxels({ nx: 20, ny: 20, nz: 6 }, 0.5);

  it('marca as células por onde o pássaro vai passar no horizonte, e só elas', () => {
    const g = grade();
    const { crenca, marcadas } = marcarObstaculos(g, [ob(1, [-2, 0, 1.25], [2, 0, 0])], 0, {
      horizonte: 1,
    });
    // de x = −2 a x = 0 em 1 s: células com centro nessa faixa ficam ocupadas
    for (const x of [-1.75, -1.25, -0.75, -0.25]) {
      const c = crenca.celulaDe(vec3(x, 0.1, 1.25));
      expect(crenca.ocupado(c.i, c.j, c.k)).toBe(true);
    }
    const longe = crenca.celulaDe(vec3(1.25, 0.1, 1.25));
    expect(crenca.ocupado(longe.i, longe.j, longe.k)).toBe(false);
    expect(g.contarOcupadas()).toBe(0); // não mexe no mapa estático
    expect(marcadas.length).toBe(crenca.contarOcupadas());
  });

  it('pessoa: marca do chão até ~1,70 m, não acima', () => {
    const { crenca } = marcarObstaculos(grade(), [ob(1, [0.25, 0.25, 0], [0, 0, 0], 'pessoa')], 0);
    const em = (z: number) => {
      const c = crenca.celulaDe(vec3(0.25, 0.25, z));
      return crenca.ocupado(c.i, c.j, c.k);
    };
    expect(em(0.25)).toBe(true);
    expect(em(1.25)).toBe(true);
    expect(em(1.75)).toBe(true); // célula [1,5; 2] encosta na cabeça (1,70 m) + folga
    expect(em(2.25)).toBe(false);
  });

  it('a bolha não apaga onde o obstáculo está agora', () => {
    const drone = vec3(0.25, 0.25, 0.75);
    const parado = ob(1, [0.75, 0.25, 0.75], [0, 0, 0]);
    const { crenca } = marcarObstaculos(grade(), [parado], 0, {}, { centro_W: drone, raio: 0.6 });
    const c = crenca.celulaDe(vec3(0.75, 0.25, 0.75));
    expect(crenca.ocupado(c.i, c.j, c.k)).toBe(true);
  });

  it('a bolha livre em volta do drone deixa o A* sair', () => {
    const drone = vec3(0.25, 0.25, 0.75);
    const o = ob(1, [2.25, 0.25, 0.75], [-2, 0, 0]); // vindo direto no drone
    const sem = marcarObstaculos(grade(), [o], 0);
    const com = marcarObstaculos(grade(), [o], 0, {}, { centro_W: drone, raio: 0.4 });
    const c = sem.crenca.celulaDe(drone);
    expect(sem.crenca.ocupado(c.i, c.j, c.k)).toBe(true);
    expect(com.crenca.ocupado(c.i, c.j, c.k)).toBe(false);
    const p = planejar(com.crenca, c, ind3(2, 2, 1));
    expect(p.motivo).toBe('ok');
  });
});

describe('conflito no tempo', () => {
  const reta = (t: number) => vec3(t, 0, 1); // drone a 1 m/s no eixo x

  it('acha o encontro com um pássaro cruzando o caminho', () => {
    // pássaro sai de (2, −2, 1) a 1 m/s para o norte: em t = 2 os dois estão em (2, 0, 1)
    const c = primeiroConflito(reta, [ob(9, [2, -2, 1], [0, 1, 0])], 0, 3, 0.2);
    expect(c).not.toBeNull();
    expect(c!.id).toBe(9);
    expect(c!.tempo).toBeGreaterThan(1.5);
    expect(c!.tempo).toBeLessThan(2);
  });

  it('não acusa quem passa pelo mesmo lugar em outra hora', () => {
    // mesmo cruzamento, mas o pássaro passa 1,5 s antes
    expect(primeiroConflito(reta, [ob(9, [2, -0.5, 1], [0, 1, 0])], 0, 3, 0.2)).toBeNull();
    // ou além do horizonte
    expect(primeiroConflito(reta, [ob(9, [2, -2, 1], [0, 1, 0])], 0, 1, 0.2)).toBeNull();
  });
});

describe('camada reativa (CPA)', () => {
  it('ponto de maior aproximação de dois movimentos retos', () => {
    // r₀ = (0, 1, 0) e w = (−1, 0, 0) já é o mínimo; r₀ = (2, 1, 0), w = (−1, 0, 0) → t* = 2
    expect(pontoDeMaiorAproximacao(vec3(0, 1, 0), vec3(-1, 0, 0), 5).t).toBe(0);
    const p = pontoDeMaiorAproximacao(vec3(2, 1, 0), vec3(-1, 0, 0), 5);
    expect(p.t).toBeCloseTo(2, 12);
    expect(p.separacao).toEqual(vec3(0, 1, 0));
    // afastando-se: t* = 0
    expect(pontoDeMaiorAproximacao(vec3(2, 1, 0), vec3(1, 0, 0), 5).t).toBe(0);
  });

  it('empurra para longe de quem vai passar perto, e não reage a quem passa longe', () => {
    // drone parado na origem; pássaro vindo pelo leste, passando 0,2 m ao norte
    const perto = desvioReativo(ZERO, ZERO, [ob(1, [1, 0.2, 0], [-2, 0, 0])], 0);
    expect(perto.ameacas).toHaveLength(1);
    expect(perto.desvio_W.y).toBeLessThan(-0.1); // foge para o sul
    const longe = desvioReativo(ZERO, ZERO, [ob(1, [1, 1.5, 0], [-2, 0, 0])], 0);
    expect(norma(longe.desvio_W)).toBe(0);
  });

  it('de frente: foge para o lado', () => {
    const r = desvioReativo(ZERO, vec3(1, 0, 0), [ob(1, [1.5, 0, 0], [-1, 0, 0])], 0);
    expect(Math.abs(r.desvio_W.y)).toBeGreaterThan(0.2);
    expect(Math.abs(r.desvio_W.x)).toBeLessThan(1e-9);
  });

  it('desvioSeguro encolhe o desvio que entraria numa parede', () => {
    const livre = (_a: unknown, b: Vec3) => b.x < 0.3 && Math.abs(b.y) < 0.1 && b.z < 0.1;
    expect(desvioSeguro(ZERO, vec3(0.8, 0, 0), livre).x).toBeCloseTo(0.2, 12);
    expect(desvioSeguro(ZERO, vec3(0.8, 0, 0), () => false)).toEqual(ZERO);
  });

  it('desvioSeguro tenta passar por cima quando o lado está bloqueado', () => {
    const livre = (_a: unknown, b: { x: number; y: number }) => Math.hypot(b.x, b.y) < 0.05; // tubo vertical
    expect(desvioSeguro(ZERO, vec3(0, 0.6, 0), livre)).toEqual(vec3(0, 0, 0.6));
  });

  it('desvioSeguro foge de lado quando a direção pedida dá na parede', () => {
    const livre = (_a: unknown, b: { y: number }) => b.y < 0.1; // parede ao norte
    const d = desvioSeguro(ZERO, vec3(0, 0.6, 0), livre);
    expect(Math.abs(d.x)).toBeCloseTo(0.6, 12);
    expect(d.y).toBeCloseTo(0, 12);
  });
});
