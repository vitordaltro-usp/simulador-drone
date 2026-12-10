import { describe, expect, it } from 'vitest';
import { distancia, norma, vec3 } from '../../src/core/vec3';
import {
  picos,
  dentroDosLimites,
  LIMITES_TRAJETORIA_PADRAO,
} from '../../src/planning/limitesTrajetoria';
import { gerarTrajetoria } from '../../src/planning/trajetoria';
import { iniciarVoo, iniciarVooSuave } from '../../src/sim/navegacao';
import { SeguidorTrajetoria, TEMPO_DECOLAGEM_MAX } from '../../src/sim/seguidorTrajetoria';
import { Simulador3D } from '../../src/sim/simulador3d';
import { CENARIOS_PRONTOS, cenarioLabirinto } from '../../src/world/cenario';

interface Medidas {
  tempo: number;
  /** maior distância entre o drone e a referência, depois de 0,5 s de trajetória */
  erroMax: number;
  velMax: number;
}

/** Voa a trajetória até terminar (+1 s pairando) e mede o seguimento. */
function voarSuave(sim: Simulador3D, tMax = 60): Medidas {
  let erroMax = 0;
  let velMax = 0;
  while (sim.tempo < tMax && !sim.colisao && !sim.trajetoria?.terminou) {
    sim.avancar(5); // um ciclo do laço de posição
    const s = sim.trajetoria!;
    if (s.etapa === 'seguindo' && s.tTraj > 0.5) {
      erroMax = Math.max(erroMax, distancia(sim.estado.pos_W, s.referencia.pos_W));
      velMax = Math.max(velMax, norma(sim.estado.vel_W));
    }
  }
  const tempo = sim.tempo;
  sim.avancar(500);
  return { tempo, erroMax, velMax };
}

describe('voo suave (Fase 4)', () => {
  // "Pronto quando: o drone faz o percurso rápido e suave, sem violar limites físicos."
  for (const [nome, criar] of Object.entries(CENARIOS_PRONTOS)) {
    it(`${nome}: chega sem bater, seguindo a trajetória de perto e dentro dos limites`, () => {
      const c = criar();
      const sim = new Simulador3D();
      const { plano, trajetoria } = iniciarVooSuave(sim, c);
      expect(plano.motivo).toBe('ok');
      expect(trajetoria!.colide).toBe(false);
      const lim = LIMITES_TRAJETORIA_PADRAO;
      expect(dentroDosLimites(picos(trajetoria!.trajetoria, 0.005), lim, 0.01)).toBe(true);

      const m = voarSuave(sim);
      expect(sim.colisao).toBeNull();
      expect(sim.trajetoria?.terminou).toBe(true);
      expect(distancia(sim.estado.pos_W, c.mundo.centro(c.chegada))).toBeLessThan(0.05);
      expect(m.erroMax).toBeLessThan(0.08);
      expect(m.velMax).toBeLessThan(lim.vMax * 1.05);
    });
  }

  it('labirinto: bem mais rápido que parando em cada waypoint (Fase 3)', () => {
    const c = cenarioLabirinto();
    const parando = new Simulador3D();
    iniciarVoo(parando, c);
    while (parando.tempo < 60 && !parando.missao?.terminou) parando.avancar(50);
    const suave = new Simulador3D();
    iniciarVooSuave(suave, cenarioLabirinto());
    const m = voarSuave(suave);
    expect(m.tempo).toBeLessThan(0.75 * parando.tempo);
  });

  it('sem feedforward o drone fica muito atrás da referência', () => {
    const sim = new Simulador3D();
    iniciarVooSuave(sim, cenarioLabirinto(), {}, {}, false);
    expect(voarSuave(sim).erroMax).toBeGreaterThan(0.5);
  });
});

describe('SeguidorTrajetoria', () => {
  const tr = gerarTrajetoria([vec3(0, 0, 1), vec3(0, 2, 1), vec3(-2, 2, 1)], [2, 2]);

  it('decola até o início com o nariz já virado para o primeiro trecho', () => {
    const s = new SeguidorTrajetoria(tr);
    const ref = s.atualizar(0, vec3(0, 0, 0), vec3(0, 0, 0));
    expect(s.etapa).toBe('decolando');
    expect(ref.pos_W).toEqual(vec3(0, 0, 1));
    expect(ref.psi).toBeCloseTo(Math.PI / 2, 12);
  });

  it('se não consegue chegar ao início, começa assim mesmo depois do tempo limite (parado)', () => {
    const s = new SeguidorTrajetoria(tr);
    const longe = vec3(0, 0, 0.7); // 30 cm abaixo do início, parado
    s.atualizar(0, longe, vec3(0, 0, 0));
    s.atualizar(TEMPO_DECOLAGEM_MAX - 0.1, longe, vec3(0, 0, 0));
    expect(s.etapa).toBe('decolando');
    // ainda se mexendo: espera
    s.atualizar(TEMPO_DECOLAGEM_MAX + 0.1, longe, vec3(0.5, 0, 0));
    expect(s.etapa).toBe('decolando');
    s.atualizar(TEMPO_DECOLAGEM_MAX + 0.2, longe, vec3(0, 0, 0));
    expect(s.etapa).toBe('seguindo');
    expect(s.comecouPorTempo).toBe(true);
    s.reiniciar();
    expect(s.comecouPorTempo).toBe(false);
  });

  it('segue o tempo da trajetória a partir de quando chegou ao início', () => {
    const s = new SeguidorTrajetoria(tr);
    s.atualizar(3, vec3(0, 0, 1), vec3(0, 0, 0));
    expect(s.etapa).toBe('seguindo');
    const ref = s.atualizar(4, vec3(0, 0, 1), vec3(0, 0, 0));
    expect(s.tTraj).toBe(1);
    expect(ref.vel_W).toEqual(tr.derivada(1, 1));
    expect(ref.jerk_W).toEqual(tr.derivada(1, 3));
    // nariz na direção da velocidade (para o norte no primeiro trecho)
    expect(ref.psi).toBeCloseTo(Math.atan2(ref.vel_W!.y, ref.vel_W!.x), 12);
    s.atualizar(3 + tr.duracao + 0.01, vec3(0, 0, 1), vec3(0, 0, 0));
    expect(s.terminou).toBe(true);
  });

  it('ψ̇ do feedforward bate com a derivada numérica do rumo', () => {
    const s = new SeguidorTrajetoria(tr);
    s.atualizar(0, vec3(0, 0, 1), vec3(0, 0, 0));
    const t = 2.1; // fazendo a curva
    const a = s.atualizar(t, vec3(0, 0, 1), vec3(0, 0, 0));
    const b = s.atualizar(t + 1e-5, vec3(0, 0, 1), vec3(0, 0, 0));
    expect(a.psiPonto!).toBeCloseTo((b.psi - a.psi) / 1e-5, 3);
  });
});
