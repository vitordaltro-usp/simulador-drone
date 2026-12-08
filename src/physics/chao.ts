import { deEixoAngulo, guinada } from '../core/quat';
import { EZ, vec3, ZERO } from '../core/vec3';
import type { EstadoPlanar } from './planar';
import type { EstadoQuad } from './quadricoptero';

/**
 * Contato com o chão (plano z = 0), no modelo mais simples possível:
 * se o drone chegou ao chão, ele para ali e fica nivelado. Serve para a
 * decolagem e para não atravessar o chão; não é um modelo de impacto.
 *
 * Retorna o estado corrigido e se houve contato.
 */
export function aplicarChao(s: EstadoPlanar): { estado: EstadoPlanar; noChao: boolean } {
  if (s.z > 0 || (s.z === 0 && s.vz > 0)) return { estado: s, noChao: false };
  return {
    estado: { y: s.y, z: 0, phi: 0, vy: 0, vz: Math.max(0, s.vz), omega: 0 },
    noChao: true,
  };
}

/**
 * Chão para o drone 3D, mesmo modelo simples: ao tocar z = 0 o drone para,
 * fica nivelado (mantém só a guinada) e as velocidades zeram. Os motores
 * continuam girando: se o empuxo passar do peso, ele decola no passo seguinte.
 */
export function aplicarChao3D(s: EstadoQuad): { estado: EstadoQuad; noChao: boolean } {
  if (s.pos_W.z > 0 || (s.pos_W.z === 0 && s.vel_W.z > 0)) return { estado: s, noChao: false };
  return {
    estado: {
      pos_W: vec3(s.pos_W.x, s.pos_W.y, 0),
      vel_W: vec3(0, 0, Math.max(0, s.vel_W.z)),
      q_WB: deEixoAngulo(EZ, guinada(s.q_WB)),
      omega_B: ZERO,
      motores: s.motores,
    },
    noChao: true,
  };
}
