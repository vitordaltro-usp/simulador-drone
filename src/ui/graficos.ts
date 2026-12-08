import uPlot from 'uplot';
import 'uplot/dist/uPlot.min.css';

const ALTURA = 130; // px

/** Um gráfico de telemetria: várias séries contra o tempo. */
export interface DefinicaoGrafico {
  titulo: string;
  unidade: string;
  series: { rotulo: string; cor: string; tracejado?: boolean }[];
}

export class GraficoTelemetria {
  readonly plot: uPlot;

  constructor(def: DefinicaoGrafico, container: HTMLElement) {
    const opcoes: uPlot.Options = {
      title: def.titulo,
      width: container.clientWidth - 16,
      height: ALTURA,
      legend: { live: false },
      cursor: { show: false },
      scales: { x: { time: false } },
      axes: [
        { stroke: '#8b949e', grid: { stroke: '#21262d' }, label: 't (s)', labelSize: 14, size: 32 },
        { stroke: '#8b949e', grid: { stroke: '#21262d' }, label: def.unidade, labelSize: 14 },
      ],
      series: [
        {},
        ...def.series.map((s) => ({
          label: s.rotulo,
          stroke: s.cor,
          width: 1.5,
          ...(s.tracejado ? { dash: [6, 4] } : {}),
        })),
      ],
    };
    const vazio = [[], ...def.series.map(() => [])] as uPlot.AlignedData;
    this.plot = new uPlot(opcoes, vazio, container);
  }

  atualizar(dados: number[][]): void {
    this.plot.setData(dados as uPlot.AlignedData);
  }

  redimensionar(largura: number): void {
    this.plot.setSize({ width: largura, height: ALTURA });
  }
}
