import type { EstadoPlanar } from './planar';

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
