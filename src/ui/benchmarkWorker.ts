/// <reference lib="webworker" />
/**
 * Worker da página de benchmark: roda o núcleo fora da thread principal,
 * para a página não travar (cada episódio leva de 0,1 a 3 s de CPU).
 */
import { medirEpisodio, resumir, tarefasBenchmark } from '../sim/benchmark';
import { MASSAS_ROBUSTEZ, respostaDegrau, VENTOS_ROBUSTEZ, vooRobustez } from '../sim/ensaios';

export type PedidoBenchmark = { tipo: 'navegacao'; n: number } | { tipo: 'ensaios' };

self.onmessage = (ev: MessageEvent<PedidoBenchmark>) => {
  const pedido = ev.data;
  if (pedido.tipo === 'navegacao') {
    const tarefas = tarefasBenchmark(pedido.n);
    const total = tarefas.reduce((s, t) => s + t.seeds.length, 0);
    let feitos = 0;
    for (const t of tarefas) {
      const eps = t.seeds.map((seed) => {
        const m = medirEpisodio(t.suite, t.cenario, seed);
        feitos++;
        self.postMessage({ tipo: 'progresso', feitos, total });
        return m;
      });
      self.postMessage({ tipo: 'resumo', resumo: resumir(eps) });
    }
    self.postMessage({ tipo: 'fim' });
  } else {
    self.postMessage({ tipo: 'degraus', degraus: [respostaDegrau('x'), respostaDegrau('z')] });
    for (const m of MASSAS_ROBUSTEZ)
      for (const v of VENTOS_ROBUSTEZ) self.postMessage({ tipo: 'robustez', r: vooRobustez(m, v) });
    self.postMessage({ tipo: 'fim-ensaios' });
  }
};
