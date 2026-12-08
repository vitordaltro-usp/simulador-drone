import { MANCHES_NEUTROS, type Manches } from '../control/manual';

/**
 * Teclado e gamepad → manches em [−1, 1] (src/control/manual.ts).
 *
 * Teclado (no estilo de um rádio modo 2):
 *   W / S     acelerador (solto = hover)       A / D   guinada
 *   ↑ / ↓     arfagem (frente / trás)          ← / →   rolagem
 * As teclas não pulam de 0 para 1: o manche "anda" até lá em ~0,2 s, o que
 * imita um polegar e deixa o voo no teclado bem mais suave.
 *
 * Gamepad (layout "standard" da Gamepad API, modo 2):
 *   eixo 0 guinada, eixo 1 acelerador (invertido), eixo 2 rolagem, eixo 3 arfagem (invertido)
 */

const TECLAS: Record<string, [keyof Manches, number]> = {
  KeyW: ['acelerador', 1],
  KeyS: ['acelerador', -1],
  KeyA: ['guinada', -1],
  KeyD: ['guinada', 1],
  ArrowUp: ['arfagem', 1],
  ArrowDown: ['arfagem', -1],
  ArrowLeft: ['rolagem', -1],
  ArrowRight: ['rolagem', 1],
};

const ZONA_MORTA = 0.08;
const TEMPO_SUBIDA = 0.2; // s, do centro à ponta no teclado

/**
 * true se o foco está num campo onde as teclas digitam algo (caixa de número
 * do painel). Caixas de seleção e menus não contam: depois de clicar neles as
 * teclas de voo continuam valendo.
 */
export function focoEmCampoDeTexto(alvo: EventTarget | null): boolean {
  return (
    (alvo instanceof HTMLInputElement && alvo.type !== 'checkbox') ||
    alvo instanceof HTMLTextAreaElement
  );
}

export class Entrada {
  readonly manches: Manches = { ...MANCHES_NEUTROS };
  private readonly pressionadas = new Set<string>();
  gamepadConectado = false;

  constructor(alvo: Window) {
    alvo.addEventListener('keydown', (ev) => {
      if (focoEmCampoDeTexto(ev.target)) return;
      if (ev.code in TECLAS) {
        this.pressionadas.add(ev.code);
        ev.preventDefault();
      }
    });
    alvo.addEventListener('keyup', (ev) => this.pressionadas.delete(ev.code));
    alvo.addEventListener('blur', () => this.pressionadas.clear());
  }

  /** As teclas de voo que estão sendo usadas (para não confundir com atalhos). */
  static eTeclaDeVoo(codigo: string): boolean {
    return codigo in TECLAS;
  }

  atualizar(dt: number): Manches {
    const gp = this.lerGamepad();
    this.gamepadConectado = gp !== null;
    if (gp) {
      Object.assign(this.manches, gp);
      return this.manches;
    }
    const alvo: Manches = { ...MANCHES_NEUTROS };
    for (const codigo of this.pressionadas) {
      const t = TECLAS[codigo];
      if (t) alvo[t[0]] += t[1];
    }
    const passo = dt / TEMPO_SUBIDA;
    for (const k of Object.keys(alvo) as (keyof Manches)[]) {
      const d = Math.max(-1, Math.min(1, alvo[k])) - this.manches[k];
      this.manches[k] += Math.max(-passo, Math.min(passo, d));
    }
    return this.manches;
  }

  private lerGamepad(): Manches | null {
    const gp = navigator.getGamepads?.().find((g) => g && g.connected);
    if (!gp || gp.axes.length < 4) return null;
    const eixo = (i: number) => {
      const v = gp.axes[i] ?? 0;
      return Math.abs(v) < ZONA_MORTA ? 0 : v;
    };
    return { guinada: eixo(0), acelerador: -eixo(1), rolagem: eixo(2), arfagem: -eixo(3) };
  }
}
