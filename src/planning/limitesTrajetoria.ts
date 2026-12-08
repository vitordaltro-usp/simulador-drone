import { norma, type Vec3 } from '../core/vec3';
import {
  gerarTrajetoria,
  type EstadoInicialTrajetoria,
  temposTrapezoidais,
  TrajetoriaPolinomial,
  type OrdemTrajetoria,
} from './trajetoria';

/**
 * Alocação de tempo e verificação de limites físicos (Fase 4).
 *
 * O formato da trajetória depende só das PROPORÇÕES entre os tempos dos
 * trechos; a escala total decide a velocidade. Isso dá um truque simples
 * (Mellinger & Kumar 2011, seção IV): se todos os tempos forem multiplicados
 * por k, o caminho no espaço é o mesmo e
 *
 *     velocidade ÷ k      aceleração ÷ k²      jerk ÷ k³
 *
 * (os coeficientes em τ nem mudam). Então:
 *   1. chute inicial por trecho (perfil trapezoidal);
 *   2. alguns ajustes locais: trechos que estouram os limites ganham tempo,
 *      trechos folgados perdem (deixa a velocidade mais uniforme);
 *   3. escala global k para encostar exatamente no limite mais apertado;
 *   4. confere empuxo e inclinação (que dependem de a + g, não escalam tão
 *      bonito) e, se precisar, vai aumentando k aos poucos.
 */

const G = 9.81;
const RAD = Math.PI / 180;

export interface LimitesTrajetoria {
  /** velocidade máxima (norma), m/s */
  vMax: number;
  /** aceleração máxima (norma, sem contar a gravidade), m/s² */
  aMax: number;
  /** inclinação máxima do empuxo em relação à vertical, rad */
  inclinacaoMax: number;
  /** empuxo máximo por massa usado pela trajetória, m/s² (o resto fica para o controle corrigir erros) */
  empuxoMaxPorMassa: number;
}

/** Crazyflie: empuxo máx. ≈ 4·0,148 N / 0,027 kg ≈ 21,9 m/s²; usamos 75% disso. */
export const LIMITES_TRAJETORIA_PADRAO: LimitesTrajetoria = {
  vMax: 3,
  aMax: 5,
  inclinacaoMax: 30 * RAD,
  empuxoMaxPorMassa: 0.75 * ((4 * 0.148) / 0.027),
};

export interface PicosTrajetoria {
  vel: number;
  acel: number;
  /** ângulo entre a + g·ẑ e a vertical, rad */
  inclinacao: number;
  /** ‖a + g·ẑ‖, m/s² */
  empuxoPorMassa: number;
}

/** Inclinação e empuxo por massa pedidos por uma aceleração (o drone precisa gerar a + g·ẑ). */
export function empuxoNecessario(acel_W: Vec3): { inclinacao: number; empuxoPorMassa: number } {
  const fz = acel_W.z + G;
  const fh = Math.hypot(acel_W.x, acel_W.y);
  return { inclinacao: Math.atan2(fh, fz), empuxoPorMassa: Math.hypot(fh, fz) };
}

/**
 * Valores máximos ao longo da trajetória (ou só do trecho `trecho`),
 * amostrando a cada `dt` segundos.
 */
export function picos(traj: TrajetoriaPolinomial, dt = 0.01, trecho?: number): PicosTrajetoria {
  const t0 = trecho === undefined ? 0 : traj.inicios[trecho]!;
  const t1 = trecho === undefined ? traj.duracao : t0 + traj.tempos[trecho]!;
  // (no máximo 20 000 amostras, para uma trajetória absurda não travar tudo)
  const n = Math.min(20000, Math.max(2, Math.ceil((t1 - t0) / dt)));
  const r: PicosTrajetoria = { vel: 0, acel: 0, inclinacao: 0, empuxoPorMassa: 0 };
  for (let s = 0; s <= n; s++) {
    // fica um fio dentro do trecho, para não ler o polinômio do vizinho na emenda
    const t = Math.min(t0 + ((t1 - t0) * s) / n, t1 - 1e-9);
    const v = traj.derivada(t, 1);
    const a = traj.derivada(t, 2);
    const e = empuxoNecessario(a);
    r.vel = Math.max(r.vel, norma(v));
    r.acel = Math.max(r.acel, norma(a));
    r.inclinacao = Math.max(r.inclinacao, e.inclinacao);
    r.empuxoPorMassa = Math.max(r.empuxoPorMassa, e.empuxoPorMassa);
  }
  return r;
}

export function dentroDosLimites(p: PicosTrajetoria, l: LimitesTrajetoria, folga = 1e-6): boolean {
  return (
    p.vel <= l.vMax * (1 + folga) &&
    p.acel <= l.aMax * (1 + folga) &&
    p.inclinacao <= l.inclinacaoMax * (1 + folga) &&
    p.empuxoPorMassa <= l.empuxoMaxPorMassa * (1 + folga)
  );
}

/**
 * Fator de tempo que leva os picos de velocidade e aceleração exatamente ao
 * limite: max(v/vMax, √(a/aMax)). Maior que 1 = precisa desacelerar.
 */
function fatorVelAcel(p: PicosTrajetoria, l: LimitesTrajetoria): number {
  return Math.max(p.vel / l.vMax, Math.sqrt(p.acel / l.aMax));
}

/** Mesma trajetória com todos os tempos multiplicados por k (coeficientes iguais). */
export function escalarTempo(traj: TrajetoriaPolinomial, k: number): TrajetoriaPolinomial {
  return new TrajetoriaPolinomial(
    traj.ordem,
    traj.waypoints_W,
    traj.tempos.map((T) => T * k),
    traj.coef,
  );
}

export interface OpcoesAlocacao {
  ordem: OrdemTrajetoria;
  /** quantas rodadas de ajuste local por trecho */
  iteracoesLocais: number;
  /**
   * Largada em movimento (replanejamento da Fase 5). Aí a escala de tempo
   * deixa de ser exata: esticar o tempo dividiria também a velocidade
   * inicial, que é fixa. Então, em vez de `escalarTempo`, recalculamos a
   * trajetória com os tempos esticados, algumas vezes, até caber. Quem chama
   * deve garantir que o estado inicial já está dentro dos limites.
   */
  inicio?: EstadoInicialTrajetoria | undefined;
}

/**
 * Passos 1 a 4 do topo do arquivo. A trajetória devolvida respeita todos os
 * limites (conferido por amostragem a cada 10 ms) e encosta em pelo menos um.
 */
export function trajetoriaNosLimites(
  waypoints_W: readonly Vec3[],
  limites: LimitesTrajetoria,
  opcoes: Partial<OpcoesAlocacao> = {},
): TrajetoriaPolinomial {
  const { ordem = 4, iteracoesLocais = 8, inicio } = opcoes;
  const gerar = (t: readonly number[]) => gerarTrajetoria(waypoints_W, t, ordem, inicio);
  /** Mesmo caminho, tempos × k: exato se parte do repouso, recalculado se não. */
  const escalar = (tr: TrajetoriaPolinomial, k: number) =>
    inicio ? gerar(tr.tempos.map((T) => T * k)) : escalarTempo(tr, k);

  // 1. chute inicial
  let tempos = temposTrapezoidais(waypoints_W, limites.vMax, limites.aMax);
  let traj = gerar(tempos);

  // 2. ajuste local, amortecido (raiz do fator e no máximo ±50% por rodada)
  //    porque mexer num trecho muda também os vizinhos.
  if (traj.trechos > 1) {
    for (let it = 0; it < iteracoesLocais; it++) {
      tempos = tempos.map((T, i) => {
        const f = Math.sqrt(fatorVelAcel(picos(traj, 0.01, i), limites));
        return T * Math.min(1.5, Math.max(1 / 1.5, f));
      });
      traj = gerar(tempos);
    }
  }

  // 3. escala global para velocidade e aceleração (exata partindo do
  //    repouso). Com largada em movimento não é exata, e esticar demais
  //    piora: a velocidade e a aceleração iniciais ficam fixas e, num trecho
  //    longo, o polinômio "embala" e passa do ponto. Então repetimos com
  //    passos limitados a ±50% e paramos quando chega a 2% do limite.
  if (!inicio) {
    traj = escalarTempo(traj, fatorVelAcel(picos(traj), limites));
  } else {
    for (let it = 0; it < 6; it++) {
      const k = fatorVelAcel(picos(traj), limites);
      if (k <= 1 && k > 0.98) break;
      traj = escalar(traj, Math.min(1.5, Math.max(1 / 1.5, k)));
    }
  }

  // 4. empuxo, inclinação (e, com largada em movimento, o que sobrou do
  //    passo 3): desacelera aos poucos até caber, com um teto de tentativas
  const passo = inicio ? 1.08 : 1.03;
  const maxPassos = inicio ? 12 : 100;
  for (let it = 0; it < maxPassos && !dentroDosLimites(picos(traj), limites, 1e-3); it++) {
    traj = escalar(traj, passo);
  }
  return traj;
}
