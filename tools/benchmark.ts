/**
 * Benchmark completo (Fase 7), fora do navegador:
 *
 *   npm run benchmark            # 10 seeds por cenário
 *   npm run benchmark -- 3       # 3 seeds (rápido)
 *
 * Escreve docs/resultados.md com as tabelas de navegação, resposta a degrau
 * e robustez. Os números são determinísticos, menos os de tempo de CPU.
 */
import { writeFileSync } from 'node:fs';
import { cpus } from 'node:os';
import {
  COLUNAS_NAVEGACAO,
  linhaNavegacao,
  medirEpisodio,
  resumir,
  tabelaMarkdown,
  tarefasBenchmark,
} from '../src/sim/benchmark';
import { MASSAS_ROBUSTEZ, respostaDegrau, VENTOS_ROBUSTEZ, vooRobustez } from '../src/sim/ensaios';

const n = Number(process.argv[2] ?? 10);
const f = (x: number, c = 2) => (Number.isFinite(x) ? x.toFixed(c).replace('.', ',') : '–');
const inicio = performance.now();

const linhas: string[][] = [];
const falhas: string[] = [];
for (const t of tarefasBenchmark(n)) {
  const eps = t.seeds.map((s) => medirEpisodio(t.suite, t.cenario, s));
  const r = resumir(eps);
  linhas.push(linhaNavegacao(r));
  const ruins = eps.filter((e) => !e.chegou);
  if (ruins.length) {
    const porResultado = new Map<string, number[]>();
    for (const e of ruins)
      porResultado.set(e.resultado, [...(porResultado.get(e.resultado) ?? []), e.seed]);
    const texto = [...porResultado].map(([res, s]) => `${res} (seeds ${s.join(', ')})`).join('; ');
    falhas.push(`- ${linhaNavegacao(r)[0]}, ${t.cenario}: ${texto}`);
  }
  console.log(linhaNavegacao(r).join(' | '));
}

const degraus = (['x', 'z'] as const).map((e) => respostaDegrau(e));
const linhasDegrau = degraus.map((d) => [
  d.eixo === 'x' ? 'x (1 m para o lado)' : 'z (1 m para cima)',
  f(d.sobressinal, 1),
  f(d.tempoSubida),
  f(d.tempoAcomodacao),
  f(d.erroRegime * 1000, 1),
]);

const linhasRobustez = MASSAS_ROBUSTEZ.map((m) => [
  `${Math.round(m * 100)}%`,
  ...VENTOS_ROBUSTEZ.map((v) => {
    const r = vooRobustez(m, v);
    return r.resultado === 'chegou'
      ? `chegou, ${f(r.tempo, 1)} s, erro ${f(r.erroRms * 100, 0)} cm`
      : r.resultado === 'bateu-parede'
        ? `bateu na parede em ${f(r.tempo, 1)} s`
        : r.resultado;
  }),
]);

const segundos = (performance.now() - inicio) / 1000;
const md = `# Resultados do benchmark

> Gerado por \`npm run benchmark -- ${n}\` (\`tools/benchmark.ts\`) em ${new Date().toISOString().slice(0, 10)}, ${f(segundos, 0)} s numa máquina com ${cpus().length} núcleos. Tudo é determinístico (mesma seed = mesmo voo), menos a coluna de tempo de CPU. A página [\`benchmark.html\`](https://vitordaltro-usp.github.io/simulador-drone/benchmark.html) roda o mesmo código no navegador.

## Navegação

${n} seeds por cenário (a seed muda os agentes na Fase 5 e o ruído do LIDAR/bússola nas Fases 6 e 6b; a Fase 4 não tem nada aleatório e roda uma vez). Tempo e caminho são médias dos voos que chegaram; folgas são o pior caso entre todos os voos (distância do centro do drone à parede ou à superfície do agente; o drone tem raio de 0,07 m). "ms/plano" é a CPU média de uma chamada do planejador (A* + trajetória).

${tabelaMarkdown(COLUNAS_NAVEGACAO, linhas)}

${falhas.length ? `Voos que não chegaram:\n\n${falhas.join('\n')}` : 'Todos os voos chegaram.'}

## Resposta a degrau

Drone pairando a 1 m; o alvo pula 1 m. Controlador padrão da Fase 2, sem reajuste. Acomodação = até ficar a menos de 5 cm do alvo.

${tabelaMarkdown(['Degrau', 'Sobressinal (%)', 'Subida 10–90% (s)', 'Acomodação (s)', 'Erro em regime (mm)'], linhasDegrau)}

## Robustez

Voo da Fase 4 no labirinto com massa real diferente da que o controlador acredita (linhas) e vento constante para leste (colunas). Erro = RMS da distância à referência durante o seguimento.

${tabelaMarkdown(['Massa real', ...VENTOS_ROBUSTEZ.map((v) => `vento ${v} m/s`)], linhasRobustez)}
`;
writeFileSync('docs/resultados.md', md);
console.log(`docs/resultados.md escrito em ${segundos.toFixed(0)} s`);
