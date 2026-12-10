import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';
import '../pagina.css';
import { COLUNAS_NAVEGACAO, linhaNavegacao, type ResumoBenchmark } from '../sim/benchmark';
import {
  MASSAS_ROBUSTEZ,
  VENTOS_ROBUSTEZ,
  type ResultadoDegrau,
  type ResultadoRobustez,
} from '../sim/ensaios';
import type { PedidoBenchmark } from './benchmarkWorker';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const f = (x: number, c = 2) => (Number.isFinite(x) ? x.toFixed(c).replace('.', ',') : '–');

function novoWorker(): Worker {
  return new Worker(new URL('./benchmarkWorker.ts', import.meta.url), { type: 'module' });
}

function cabecalho(tabela: HTMLTableElement, colunas: readonly string[]): void {
  tabela.innerHTML = '';
  const tr = tabela.createTHead().insertRow();
  for (const c of colunas) {
    const th = document.createElement('th');
    th.textContent = c;
    tr.appendChild(th);
  }
  tabela.createTBody();
}

function linha(tabela: HTMLTableElement, celulas: readonly string[], classes: string[] = []): void {
  const tr = tabela.tBodies[0]!.insertRow();
  celulas.forEach((c, i) => {
    const td = tr.insertCell();
    td.textContent = c;
    if (classes[i]) td.className = classes[i];
  });
}

// ------------------------------------------------------------- navegação
let workerNav: Worker | null = null;

function rodarNavegacao(): void {
  workerNav?.terminate();
  const n = Number($<HTMLSelectElement>('n').value);
  const tabela = $<HTMLTableElement>('tabela-nav');
  cabecalho(tabela, COLUNAS_NAVEGACAO);
  const prog = $<HTMLProgressElement>('progresso');
  const status = $('status-nav');
  const inicio = performance.now();
  status.textContent = 'rodando…';
  workerNav = novoWorker();
  workerNav.onmessage = (ev: MessageEvent) => {
    const m = ev.data as
      | { tipo: 'progresso'; feitos: number; total: number }
      | { tipo: 'resumo'; resumo: ResumoBenchmark }
      | { tipo: 'fim' };
    if (m.tipo === 'progresso') {
      prog.max = m.total;
      prog.value = m.feitos;
      status.textContent = `${m.feitos} de ${m.total} voos`;
    } else if (m.tipo === 'resumo') {
      const r = m.resumo;
      const cls = r.sucessos === r.n ? 'ok' : r.sucessos === 0 ? 'ruim' : 'meio';
      linha(tabela, linhaNavegacao(r), ['', '', cls]);
      if (r.falhas.length)
        tabela.tBodies[0]!.rows[tabela.tBodies[0]!.rows.length - 1]!.title = r.falhas.join('\n');
    } else {
      status.textContent = `pronto em ${f((performance.now() - inicio) / 1000, 0)} s (passe o mouse numa linha com falhas para ver as seeds)`;
      workerNav?.terminate();
      workerNav = null;
    }
  };
  workerNav.postMessage({ tipo: 'navegacao', n } satisfies PedidoBenchmark);
}
$('rodar').addEventListener('click', rodarNavegacao);

// ------------------------------------------------------- degrau e robustez
function graficoDegrau(d: ResultadoDegrau, container: HTMLElement): void {
  const largura = Math.max(280, container.clientWidth);
  new uPlot(
    {
      title: d.eixo === 'x' ? 'Degrau de 1 m em x' : 'Degrau de 1 m em z',
      width: largura,
      height: 220,
      cursor: { show: false },
      legend: { live: false },
      scales: { x: { time: false } },
      axes: [
        { stroke: '#8b949e', grid: { stroke: '#21262d' }, label: 't (s)' },
        { stroke: '#8b949e', grid: { stroke: '#21262d' }, label: 'm' },
      ],
      series: [
        {},
        { label: 'posição', stroke: '#00a2c7', width: 2 },
        { label: 'alvo', stroke: '#ffb224', width: 1.5, dash: [6, 4] },
      ],
    },
    [d.t, d.y, d.ref],
    container,
  );
}

function rodarEnsaios(): void {
  const tDeg = $<HTMLTableElement>('tabela-degrau');
  cabecalho(tDeg, [
    'Degrau',
    'Sobressinal',
    'Subida 10–90%',
    'Acomodação (±5 cm)',
    'Erro em regime',
  ]);
  const tRob = $<HTMLTableElement>('tabela-robustez');
  cabecalho(tRob, ['Massa real', ...VENTOS_ROBUSTEZ.map((v) => `vento ${v} m/s`)]);
  const celulas = new Map<string, HTMLTableCellElement>();
  for (const m of MASSAS_ROBUSTEZ) {
    const tr = tRob.tBodies[0]!.insertRow();
    tr.insertCell().textContent = `${Math.round(m * 100)}%`;
    for (const v of VENTOS_ROBUSTEZ) {
      const td = tr.insertCell();
      td.textContent = '…';
      celulas.set(`${m}|${v}`, td);
    }
  }
  const w = novoWorker();
  w.onmessage = (ev: MessageEvent) => {
    const m = ev.data as
      | { tipo: 'degraus'; degraus: ResultadoDegrau[] }
      | { tipo: 'robustez'; r: ResultadoRobustez }
      | { tipo: 'fim-ensaios' };
    if (m.tipo === 'degraus') {
      for (const d of m.degraus) {
        graficoDegrau(d, $(`degrau-${d.eixo}`));
        linha(tDeg, [
          d.eixo,
          `${f(d.sobressinal, 1)} %`,
          `${f(d.tempoSubida)} s`,
          `${f(d.tempoAcomodacao)} s`,
          `${f(d.erroRegime * 1000, 1)} mm`,
        ]);
      }
    } else if (m.tipo === 'robustez') {
      const r = m.r;
      const td = celulas.get(`${r.fatorMassa}|${r.vento}`);
      if (!td) return;
      if (r.resultado === 'chegou') {
        td.textContent = `chegou · ${f(r.tempo, 1)} s · ${f(r.erroRms * 100, 0)} cm`;
        td.className = r.erroRms < 0.06 ? 'ok' : 'meio';
      } else {
        td.textContent =
          r.resultado === 'bateu-parede' ? `bateu na parede em ${f(r.tempo, 1)} s` : r.resultado;
        td.className = 'ruim';
      }
    } else {
      $('nota-robustez').textContent =
        'Onde bate: o integrador de velocidade é limitado a 3 m/s² na vertical e 2 m/s² na ' +
        'horizontal (anti-windup), então massa muito diferente ou vento forte deixam um erro que ele ' +
        'não apaga, e o drone voa deslocado da trajetória até encostar numa parede. Se não consegue ' +
        'chegar ao ponto de partida, o seguidor começa assim mesmo depois de 6 s.';
      w.terminate();
    }
  };
  w.postMessage({ tipo: 'ensaios' } satisfies PedidoBenchmark);
}
rodarEnsaios();
