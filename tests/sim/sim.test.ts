import { describe, expect, it } from 'vitest';
import { Acumulador } from '../../src/sim/relogio';
import { Telemetria } from '../../src/sim/telemetria';

describe('acumulador de passo fixo', () => {
  it('executa o número certo de passos e guarda a sobra', () => {
    const a = new Acumulador(0.002);
    expect(a.passos(0.005)).toBe(2);
    expect(a.passos(0.001)).toBe(1); // 0,001 de sobra + 0,001
  });

  it('limita o tempo por quadro (aba em segundo plano)', () => {
    const a = new Acumulador(0.002, 0.1);
    expect(a.passos(60)).toBe(50);
  });
});

describe('telemetria', () => {
  it('guarda as últimas N amostras em ordem', () => {
    const t = new Telemetria(['a'] as const, 3);
    for (let i = 1; i <= 5; i++) t.registrar({ a: i });
    expect(t.serie('a')).toEqual([3, 4, 5]);
  });
});
