import { describe, expect, it } from 'vitest';
import { PID } from '../../src/control/pid';

const opcoes = { min: -1, max: 1, limiteIntegral: 10, antiWindup: true };

describe('PID', () => {
  it('soma os termos P, I e D', () => {
    const pid = new PID({ kp: 2, ki: 1, kd: 0.5 }, { ...opcoes, min: -100, max: 100 });
    // P = 2·3, I = 1·3·0,1, D = 0,5·(−1)
    expect(pid.atualizar(3, -1, 0.1)).toBeCloseTo(6 + 0.3 - 0.5, 12);
  });

  it('satura a saída', () => {
    const pid = new PID({ kp: 10, ki: 0, kd: 0 }, opcoes);
    expect(pid.atualizar(5, 0, 0.01)).toBe(1);
    expect(pid.saturado).toBe(true);
  });

  it('com anti-windup, o integrador não cresce enquanto a saída está saturada', () => {
    const pid = new PID({ kp: 10, ki: 1, kd: 0 }, opcoes);
    for (let i = 0; i < 1000; i++) pid.atualizar(5, 0, 0.01);
    expect(pid.integral).toBe(0);
  });

  it('sem anti-windup, o integrador "carrega" durante a saturação', () => {
    const pid = new PID({ kp: 10, ki: 1, kd: 0 }, { ...opcoes, antiWindup: false });
    for (let i = 0; i < 1000; i++) pid.atualizar(5, 0, 0.01);
    expect(pid.integral).toBeCloseTo(50, 6);
  });

  it('com anti-windup, o integrador ainda pode descarregar na saturação', () => {
    const pid = new PID({ kp: 10, ki: 1, kd: 0 }, opcoes);
    pid.integral = 0.5;
    pid.atualizar(-5, 0, 0.01); // saturado para baixo e erro negativo: não acumula
    expect(pid.integral).toBe(0.5);
    pid.atualizar(0.01, 0, 0.01); // dentro da faixa: acumula normalmente
    expect(pid.integral).toBeCloseTo(0.5001, 12);
  });
});
