import { distancia, escala, soma, sub, type Vec3 } from '../core/vec3';
import {
  LIMITES_TRAJETORIA_PADRAO,
  trajetoriaNosLimites,
  type LimitesTrajetoria,
} from './limitesTrajetoria';
import type { EstadoInicialTrajetoria, OrdemTrajetoria, TrajetoriaPolinomial } from './trajetoria';

/**
 * Verificação de colisão da trajetória e correção (Fase 4).
 *
 * O A* + linha de visada garantem que os SEGMENTOS RETOS entre waypoints
 * estão livres. A trajetória suave não anda em cima deles: ela "arredonda" as
 * curvas e pode cortar uma quina. A correção é a de Richter, Bry & Roy
 * (2016, seção 5): se o trecho i bate, acrescenta um waypoint no meio do
 * segmento reto i e recalcula. Cada ponto novo "puxa" a curva para perto da
 * reta (que é livre), então em poucas rodadas ela passa. No limite, com
 * muitos pontos, a trajetória vira a própria linha poligonal.
 */

export interface OpcoesTrajetoriaSegura {
  ordem: OrdemTrajetoria;
  limites: LimitesTrajetoria;
  /** máximo de rodadas de correção */
  maxIteracoes: number;
  /** passo de amostragem para o teste de colisão, s */
  dtVerificacao: number;
  /** segmentos retos maiores que isto são divididos antes (ver `subdividir`), m */
  trechoMax: number;
  /** largada em movimento (replanejamento em voo, Fase 5); ausente = parado */
  inicio?: EstadoInicialTrajetoria | undefined;
}

export const OPCOES_TRAJETORIA_PADRAO: OpcoesTrajetoriaSegura = {
  ordem: 4,
  limites: LIMITES_TRAJETORIA_PADRAO,
  maxIteracoes: 10,
  dtVerificacao: 0.02,
  trechoMax: 1,
};

/**
 * Divide cada segmento reto maior que `trechoMax` em partes iguais.
 *
 * Por quê: um único polinômio por trecho não tem "velocidade de cruzeiro":
 * num trecho longo, parando nas pontas, ele acelera até o meio e já começa a
 * frear (pico ≈ 2,2× a velocidade média, para snap). Com pontos
 * intermediários na mesma reta, o ajuste de tempo por trecho consegue
 * manter a velocidade perto de vMax no meio, como um perfil trapezoidal.
 * Como os pontos novos estão em cima da reta (livre), a segurança não muda.
 */
export function subdividir(pontos: readonly Vec3[], trechoMax: number): Vec3[] {
  if (pontos.length === 0) return [];
  const saida: Vec3[] = [pontos[0]!];
  for (let i = 1; i < pontos.length; i++) {
    const a = pontos[i - 1]!;
    const b = pontos[i]!;
    const n = Math.max(1, Math.ceil(distancia(a, b) / trechoMax));
    for (let k = 1; k <= n; k++) saida.push(soma(a, escala(sub(b, a), k / n)));
  }
  return saida;
}

export interface ResultadoTrajetoria {
  trajetoria: TrajetoriaPolinomial;
  /** waypoints usados (os do plano, a subdivisão e os inseridos na correção) */
  waypoints_W: Vec3[];
  /** quantos waypoints a correção inseriu */
  inseridos: number;
  iteracoes: number;
  /** a trajetória final ainda bate? (não deveria; aí é melhor voar parando) */
  colide: boolean;
}

/**
 * Trechos da trajetória que passam por um obstáculo: amostra a cada `dt` e
 * testa cada pedacinho reto entre amostras com `livre` (a mesma regra da
 * linha de visada, com a margem de segurança).
 */
export function trechosEmColisao(
  traj: TrajetoriaPolinomial,
  livre: (a: Vec3, b: Vec3) => boolean,
  dt: number,
): number[] {
  const ruins: number[] = [];
  for (let i = 0; i < traj.trechos; i++) {
    const t0 = traj.inicios[i]!;
    const T = traj.tempos[i]!;
    const n = Math.min(5000, Math.max(2, Math.ceil(T / dt)));
    let anterior = traj.derivada(t0, 0);
    for (let s = 1; s <= n; s++) {
      const atual = traj.derivada(Math.min(t0 + (T * s) / n, t0 + T - 1e-9), 0);
      if (!livre(anterior, atual)) {
        ruins.push(i);
        break;
      }
      anterior = atual;
    }
  }
  return ruins;
}

/**
 * Gera a trajetória suave pelos waypoints, nos limites físicos, e corrige
 * até não bater (ou até `maxIteracoes`).
 */
export function trajetoriaSegura(
  waypoints_W: readonly Vec3[],
  livre: (a: Vec3, b: Vec3) => boolean,
  opcoes: Partial<OpcoesTrajetoriaSegura> = {},
): ResultadoTrajetoria {
  const o = { ...OPCOES_TRAJETORIA_PADRAO, ...opcoes };
  let pontos = subdividir(waypoints_W, o.trechoMax);
  let inseridos = 0;
  for (let it = 0; ; it++) {
    const traj = trajetoriaNosLimites(pontos, o.limites, { ordem: o.ordem, inicio: o.inicio });
    const ruins = trechosEmColisao(traj, livre, o.dtVerificacao);
    if (ruins.length === 0 || it >= o.maxIteracoes) {
      return {
        trajetoria: traj,
        waypoints_W: pontos,
        inseridos,
        iteracoes: it,
        colide: ruins.length > 0,
      };
    }
    // Insere o ponto médio de cada segmento reto problemático (de trás para
    // a frente, para os índices não andarem).
    const novos = [...pontos];
    for (const i of [...ruins].reverse()) {
      novos.splice(i + 1, 0, escala(soma(pontos[i]!, pontos[i + 1]!), 0.5));
      inseridos++;
    }
    pontos = novos;
  }
}
