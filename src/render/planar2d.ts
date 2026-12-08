import type { Referencia } from '../control/cascata';
import type { EstadoPlanar, ParametrosPlanar } from '../physics/planar';

/**
 * Desenho do drone planar em Canvas 2D. Só lê o estado, nunca altera.
 *
 * Vista: câmera no leste (+x) olhando para oeste, com z para cima. Assim,
 * +y (norte) aparece para a DIREITA da tela e a rolagem φ > 0 aparece como
 * giro ANTI-HORÁRIO. O drone está de frente para a câmera, então o rotor
 * esquerdo dele (+y_B) aparece do lado direito da tela.
 *
 * A conversão mundo → tela fica toda nesta classe.
 */
export interface Vista {
  /** pixels por metro */
  escala: number;
  /** pixel da origem do mundo (y = 0, z = 0) */
  origemX: number;
  origemY: number;
}

/** Fator de aumento do desenho do drone: um Crazyflie tem 9 cm e sumiria na tela. */
export const AUMENTO_DRONE = 4;

export class DesenhoPlanar {
  readonly ctx: CanvasRenderingContext2D;
  vista: Vista = { escala: 100, origemX: 0, origemY: 0 };
  /** faixa do mundo que deve caber na tela, m */
  readonly faixaY: [number, number] = [-2.5, 2.5];
  readonly faixaZ: [number, number] = [-0.15, 2.6];

  constructor(public readonly canvas: HTMLCanvasElement) {
    const ctx = canvas.getContext('2d');
    if (!ctx) throw new Error('Canvas 2D indisponível');
    this.ctx = ctx;
  }

  /** Ajusta o canvas ao tamanho na tela e recalcula a vista. */
  redimensionar(): void {
    const dpr = Math.min(window.devicePixelRatio, 2);
    const { clientWidth: w, clientHeight: h } = this.canvas;
    this.canvas.width = Math.round(w * dpr);
    this.canvas.height = Math.round(h * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const largura = this.faixaY[1] - this.faixaY[0];
    const altura = this.faixaZ[1] - this.faixaZ[0];
    const escala = Math.min(w / largura, h / altura);
    this.vista = {
      escala,
      origemX: w / 2 - ((this.faixaY[0] + this.faixaY[1]) / 2) * escala,
      origemY: h / 2 + ((this.faixaZ[0] + this.faixaZ[1]) / 2) * escala,
    };
  }

  paraTela(y: number, z: number): [number, number] {
    const v = this.vista;
    return [v.origemX + y * v.escala, v.origemY - z * v.escala];
  }

  paraMundo(px: number, py: number): Referencia {
    const v = this.vista;
    return { y: (px - v.origemX) / v.escala, z: (v.origemY - py) / v.escala };
  }

  desenhar(
    s: EstadoPlanar,
    ref: Referencia,
    p: ParametrosPlanar,
    fEsq: number,
    fDir: number,
    rastro: { y: number[]; z: number[] },
  ): void {
    const { ctx, canvas } = this;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    ctx.clearRect(0, 0, w, h);
    this.desenharGrade(w, h);

    // Rastro
    ctx.strokeStyle = 'rgba(0, 162, 199, 0.35)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    for (let i = 0; i < rastro.y.length; i++) {
      const [x, yy] = this.paraTela(rastro.y[i] ?? 0, rastro.z[i] ?? 0);
      if (i === 0) ctx.moveTo(x, yy);
      else ctx.lineTo(x, yy);
    }
    ctx.stroke();

    // Referência (alvo)
    const [rx, ry] = this.paraTela(ref.y, ref.z);
    ctx.strokeStyle = '#30a46c';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(rx, ry, 8, 0, 2 * Math.PI);
    ctx.moveTo(rx - 13, ry);
    ctx.lineTo(rx + 13, ry);
    ctx.moveTo(rx, ry - 13);
    ctx.lineTo(rx, ry + 13);
    ctx.stroke();

    this.desenharDrone(s, p, fEsq, fDir);
  }

  private desenharGrade(w: number, h: number): void {
    const { ctx } = this;
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#1f252d';
    ctx.fillStyle = '#5b6470';
    ctx.font = '11px system-ui, sans-serif';
    for (let y = Math.ceil(this.paraMundo(0, 0).y * 2) / 2; ; y += 0.5) {
      const [x] = this.paraTela(y, 0);
      if (x > w) break;
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, h);
      ctx.stroke();
      if (Number.isInteger(y)) ctx.fillText(`${y} m`, x + 3, this.paraTela(0, 0)[1] + 14);
    }
    for (let z = 0.5; ; z += 0.5) {
      const [, yy] = this.paraTela(0, z);
      if (yy < 0) break;
      ctx.beginPath();
      ctx.moveTo(0, yy);
      ctx.lineTo(w, yy);
      ctx.stroke();
      if (Number.isInteger(z)) ctx.fillText(`${z} m`, 4, yy - 3);
    }
    // Chão
    const [, chao] = this.paraTela(0, 0);
    ctx.fillStyle = '#1a1f26';
    ctx.fillRect(0, chao, w, h - chao);
    ctx.strokeStyle = '#3a3f44';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(0, chao);
    ctx.lineTo(w, chao);
    ctx.stroke();
  }

  private desenharDrone(s: EstadoPlanar, p: ParametrosPlanar, fEsq: number, fDir: number): void {
    const { ctx } = this;
    const [cx, cy] = this.paraTela(s.y, s.z);
    const px = p.braco * this.vista.escala * AUMENTO_DRONE; // braço em pixels

    ctx.save();
    ctx.translate(cx, cy);
    // φ > 0 é anti-horário na tela; o eixo y do canvas aponta para baixo, daí o sinal.
    ctx.rotate(-s.phi);

    // Setas de empuxo (comprimento proporcional ao empuxo do rotor)
    const seta = (x: number, f: number) => {
      const comp = (f / p.empuxoMaxRotor) * px * 1.6;
      ctx.strokeStyle = '#ffb224';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x, -px * 0.25);
      ctx.lineTo(x, -px * 0.25 - comp);
      ctx.stroke();
    };
    // Rotor esquerdo (+y_B) aparece à direita na tela.
    seta(+px, fEsq);
    seta(-px, fDir);

    // Braço e corpo
    ctx.strokeStyle = '#c9d1d9';
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(-px, 0);
    ctx.lineTo(px, 0);
    ctx.stroke();
    ctx.fillStyle = '#e5484d';
    ctx.fillRect(-px * 0.22, -px * 0.12, px * 0.44, px * 0.24);

    // Hélices
    ctx.strokeStyle = '#00a2c7';
    ctx.lineWidth = 3;
    for (const x of [-px, px]) {
      ctx.beginPath();
      ctx.moveTo(x - px * 0.45, -px * 0.25);
      ctx.lineTo(x + px * 0.45, -px * 0.25);
      ctx.stroke();
    }
    ctx.restore();
  }
}
