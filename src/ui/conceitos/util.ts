/**
 * Utilidades dos interativos da página de conceitos: canvas com DPR,
 * controles (sliders, botões, seletores) e um gráfico de linhas simples.
 * Só interface: as contas vêm do núcleo (src/core, src/physics, ...).
 */

/** Idioma da página (conceitos.html em português, conceitos-en.html em inglês). */
export const EN = document.documentElement.lang.startsWith('en');

/** Texto da interface no idioma da página. */
export const t = (pt: string, en: string): string => (EN ? en : pt);

export const CORES = {
  fundo: '#11151c',
  grade: '#1f252d',
  texto: '#9ba1a6',
  claro: '#e6e8eb',
  azul: '#00a2c7',
  verde: '#30a46c',
  vermelho: '#e5484d',
  amarelo: '#ffb224',
  roxo: '#8e4ec6',
  azulEscuro: '#3e63dd',
} as const;

/** Canvas 2D que acompanha o tamanho na tela (CSS) e a densidade de pixels. */
export class Tela {
  readonly ctx: CanvasRenderingContext2D;
  largura = 0;
  altura = 0;
  aoRedimensionar: (() => void) | null = null;

  constructor(readonly canvas: HTMLCanvasElement) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error(t('Canvas 2D indisponível', '2D canvas unavailable'));
    this.ctx = ctx;
    this.ajustar();
    new ResizeObserver(() => {
      this.ajustar();
      this.aoRedimensionar?.();
    }).observe(canvas);
  }

  ajustar(): void {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.largura = this.canvas.clientWidth;
    this.altura = this.canvas.clientHeight;
    this.canvas.width = Math.round(this.largura * dpr);
    this.canvas.height = Math.round(this.altura * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  limpar(cor: string = CORES.fundo): void {
    this.ctx.fillStyle = cor;
    this.ctx.fillRect(0, 0, this.largura, this.altura);
  }

  /** Posição do evento em pixels CSS dentro do canvas. */
  ponto(ev: MouseEvent | PointerEvent): [number, number] {
    const r = this.canvas.getBoundingClientRect();
    return [ev.clientX - r.left, ev.clientY - r.top];
  }
}

/** Cria um elemento com classe e texto opcionais. */
export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  classe = '',
  texto = '',
): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (classe) e.className = classe;
  if (texto) e.textContent = texto;
  return e;
}

/** Monta o esqueleto de um interativo: área do canvas + painel de controles + saída. */
export function montarInterativo(
  raiz: HTMLElement,
  alturaCanvas = 320,
): { canvas: HTMLCanvasElement; controles: HTMLElement; saida: HTMLElement } {
  raiz.replaceChildren();
  const canvas = el('canvas', 'tela');
  canvas.style.height = `${alturaCanvas}px`;
  const lado = el('div', 'lado');
  const controles = el('div', 'controles');
  const saida = el('div', 'saida');
  lado.append(controles, saida);
  raiz.append(canvas, lado);
  return { canvas, controles, saida };
}

export interface OpcoesSlider {
  rotulo: string;
  min: number;
  max: number;
  passo: number;
  valor: number;
  /** texto mostrado ao lado (padrão: o número com 2 casas) */
  formato?: (v: number) => string;
  aoMudar: (v: number) => void;
}

export interface Slider {
  readonly input: HTMLInputElement;
  valor: number;
}

export function slider(pai: HTMLElement, o: OpcoesSlider): Slider {
  const linha = el('label', 'slider');
  const nome = el('span', 'nome', o.rotulo);
  const input = el('input');
  input.type = 'range';
  input.min = String(o.min);
  input.max = String(o.max);
  input.step = String(o.passo);
  input.value = String(o.valor);
  const valor = el('span', 'valor');
  const fmt = o.formato ?? ((v: number) => v.toFixed(2));
  const atualizar = () => {
    const v = Number(input.value);
    valor.textContent = fmt(v);
    o.aoMudar(v);
  };
  input.addEventListener('input', atualizar);
  valor.textContent = fmt(o.valor);
  linha.append(nome, input, valor);
  pai.append(linha);
  return {
    input,
    get valor() {
      return Number(input.value);
    },
    set valor(v: number) {
      input.value = String(v);
      valor.textContent = fmt(Number(input.value));
      o.aoMudar(Number(input.value));
    },
  };
}

export function botao(
  pai: HTMLElement,
  rotulo: string,
  aoClicar: () => void,
  classe = '',
): HTMLButtonElement {
  const b = el('button', classe, rotulo);
  b.type = 'button';
  b.addEventListener('click', aoClicar);
  pai.append(b);
  return b;
}

/** Botão "tente quebrar": mostra o erro clássico. */
export const botaoQuebrar = (pai: HTMLElement, rotulo: string, aoClicar: () => void) =>
  botao(pai, `💥 ${rotulo}`, aoClicar, 'quebrar');

export function seletor<T extends string>(
  pai: HTMLElement,
  rotulo: string,
  opcoes: readonly (readonly [T, string])[],
  valor: T,
  aoMudar: (v: T) => void,
): HTMLSelectElement {
  const linha = el('label', 'slider');
  linha.append(el('span', 'nome', rotulo));
  const s = el('select');
  for (const [v, texto] of opcoes) {
    const op = el('option', '', texto);
    op.value = v;
    s.append(op);
  }
  s.value = valor;
  s.addEventListener('change', () => aoMudar(s.value as T));
  linha.append(s);
  pai.append(linha);
  return s;
}

export function caixaMarcar(
  pai: HTMLElement,
  rotulo: string,
  valor: boolean,
  aoMudar: (v: boolean) => void,
): HTMLInputElement {
  const linha = el('label', 'marcar');
  const c = el('input');
  c.type = 'checkbox';
  c.checked = valor;
  c.addEventListener('change', () => aoMudar(c.checked));
  linha.append(c, el('span', '', rotulo));
  pai.append(linha);
  return c;
}

export const fmt = (v: number, casas = 2): string =>
  Number.isFinite(v)
    ? (EN ? v.toFixed(casas) : v.toFixed(casas).replace('.', ',')).replace('-', '−')
    : '∞';

// ------------------------------------------------------------------ gráfico

export interface Serie {
  x: readonly number[];
  y: readonly number[];
  cor: string;
  rotulo?: string;
  tracejada?: boolean;
}

export interface Retangulo {
  x: number;
  y: number;
  w: number;
  h: number;
}

export interface OpcoesGrafico {
  xMin: number;
  xMax: number;
  yMin?: number;
  yMax?: number;
  rotuloX?: string;
  rotuloY?: string;
  /** linhas horizontais de referência */
  linhasY?: readonly { y: number; cor: string; rotulo?: string }[];
}

/** Gráfico de linhas simples, com eixos, grade e legenda. */
export function grafico(
  ctx: CanvasRenderingContext2D,
  area: Retangulo,
  series: readonly Serie[],
  o: OpcoesGrafico,
): void {
  let yMin = o.yMin ?? Infinity;
  let yMax = o.yMax ?? -Infinity;
  if (o.yMin === undefined || o.yMax === undefined) {
    for (const s of series)
      for (const v of s.y) {
        if (!Number.isFinite(v)) continue;
        if (o.yMin === undefined) yMin = Math.min(yMin, v);
        if (o.yMax === undefined) yMax = Math.max(yMax, v);
      }
    for (const l of o.linhasY ?? []) {
      if (o.yMin === undefined) yMin = Math.min(yMin, l.y);
      if (o.yMax === undefined) yMax = Math.max(yMax, l.y);
    }
  }
  if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) [yMin, yMax] = [-1, 1];
  if (yMax - yMin < 1e-9) [yMin, yMax] = [yMin - 1, yMax + 1];
  const folga = (yMax - yMin) * 0.06;
  if (o.yMin === undefined) yMin -= folga;
  if (o.yMax === undefined) yMax += folga;

  const m = { esq: 46, dir: 10, cima: 18, baixo: 22 };
  const px = (x: number) =>
    area.x + m.esq + ((x - o.xMin) / (o.xMax - o.xMin)) * (area.w - m.esq - m.dir);
  const py = (y: number) =>
    area.y + area.h - m.baixo - ((y - yMin) / (yMax - yMin)) * (area.h - m.cima - m.baixo);

  ctx.save();
  ctx.font = '11px system-ui, sans-serif';
  ctx.lineWidth = 1;
  // grade e marcas
  ctx.strokeStyle = CORES.grade;
  ctx.fillStyle = CORES.texto;
  for (const v of marcas(yMin, yMax, 5)) {
    const y = py(v);
    ctx.beginPath();
    ctx.moveTo(px(o.xMin), y);
    ctx.lineTo(px(o.xMax), y);
    ctx.stroke();
    ctx.textAlign = 'right';
    ctx.fillText(fmtMarca(v), area.x + m.esq - 4, y + 4);
  }
  for (const v of marcas(o.xMin, o.xMax, 6)) {
    const x = px(v);
    ctx.beginPath();
    ctx.moveTo(x, py(yMin));
    ctx.lineTo(x, py(yMax));
    ctx.stroke();
    ctx.textAlign = 'center';
    ctx.fillText(fmtMarca(v), x, area.y + area.h - 6);
  }
  if (o.rotuloX) {
    ctx.textAlign = 'right';
    ctx.fillText(o.rotuloX, area.x + area.w - m.dir, area.y + area.h - 6 - 12);
  }
  if (o.rotuloY) {
    ctx.textAlign = 'left';
    ctx.fillText(o.rotuloY, area.x + m.esq + 4, area.y + 12);
  }

  // recorte na área útil
  ctx.beginPath();
  ctx.rect(px(o.xMin), py(yMax), px(o.xMax) - px(o.xMin), py(yMin) - py(yMax));
  ctx.clip();

  for (const l of o.linhasY ?? []) {
    ctx.strokeStyle = l.cor;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(px(o.xMin), py(l.y));
    ctx.lineTo(px(o.xMax), py(l.y));
    ctx.stroke();
    ctx.setLineDash([]);
  }
  ctx.lineWidth = 2;
  for (const s of series) {
    ctx.strokeStyle = s.cor;
    ctx.setLineDash(s.tracejada ? [5, 4] : []);
    ctx.beginPath();
    let comecou = false;
    for (let i = 0; i < s.x.length; i++) {
      const xv = s.x[i]!;
      const yv = s.y[i]!;
      if (!Number.isFinite(yv)) {
        comecou = false;
        continue;
      }
      const yc = Math.max(-1e4, Math.min(1e4, py(yv)));
      if (!comecou) ctx.moveTo(px(xv), yc);
      else ctx.lineTo(px(xv), yc);
      comecou = true;
    }
    ctx.stroke();
  }
  ctx.restore();

  // legenda
  ctx.save();
  ctx.font = '11px system-ui, sans-serif';
  let lx = area.x + area.w - m.dir;
  ctx.textAlign = 'right';
  for (const s of [...series].reverse()) {
    if (!s.rotulo) continue;
    ctx.fillStyle = s.cor;
    ctx.fillText(s.rotulo, lx, area.y + 12);
    lx -= ctx.measureText(s.rotulo).width + 14;
  }
  ctx.restore();
}

function marcas(min: number, max: number, n: number): number[] {
  const bruto = (max - min) / n;
  const pot = Math.pow(10, Math.floor(Math.log10(bruto)));
  const passo = [1, 2, 5, 10].map((k) => k * pot).find((p) => p >= bruto) ?? bruto;
  const lista: number[] = [];
  for (let v = Math.ceil(min / passo) * passo; v <= max + 1e-9; v += passo) lista.push(v);
  return lista;
}

function fmtMarca(v: number): string {
  if (Math.abs(v) < 1e-9) return '0';
  const a = Math.abs(v);
  const casas = a >= 100 ? 0 : a >= 1 ? 1 : 2;
  const txt = Number(v.toFixed(casas)).toString();
  return (EN ? txt : txt.replace('.', ',')).replace('-', '−');
}

/** Executa `quadro(dt)` a cada frame enquanto o elemento estiver visível na tela. */
export function animarQuandoVisivel(elemento: HTMLElement, quadro: (dt: number) => void): void {
  let visivel = false;
  let ultimo = 0;
  let pedido = 0;
  const laco = (t: number) => {
    const dt = ultimo ? Math.min((t - ultimo) / 1000, 0.05) : 0;
    ultimo = t;
    quadro(dt);
    if (visivel) pedido = requestAnimationFrame(laco);
  };
  new IntersectionObserver((entradas) => {
    const agora = entradas.some((e) => e.isIntersecting);
    if (agora && !visivel) {
      visivel = true;
      ultimo = 0;
      pedido = requestAnimationFrame(laco);
    } else if (!agora && visivel) {
      visivel = false;
      cancelAnimationFrame(pedido);
    }
  }).observe(elemento);
}
