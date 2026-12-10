import { misturarX } from '../../control/mixerX';
import { CRAZYFLIE_3D, G, empuxoMaxMotor, geometriaX } from '../../physics/quadricoptero';
import { vec3 } from '../../core/vec3';
import {
  CORES,
  Tela,
  botao,
  botaoQuebrar,
  el,
  fmt,
  montarInterativo,
  slider,
  type Slider,
  t,
} from './util';

/**
 * Mixer do Quad X (src/control/mixerX.ts): você pede empuxo total e torques,
 * ele devolve o empuxo de cada motor, respeitando 0 ≤ f ≤ f_max.
 * Vista de cima, frente do drone para cima da tela.
 */
export function demoMixer(raiz: HTMLElement): void {
  const { canvas, controles, saida } = montarInterativo(raiz, 320);
  const tela = new Tela(canvas);
  const p = CRAZYFLIE_3D;
  const fMax = empuxoMaxMotor(p);
  const peso = p.massa * G;
  const est = { T: peso, tx: 0, ty: 0, tz: 0 };
  const motores = geometriaX(p.braco);

  function desenhar() {
    const tau = vec3(est.tx / 1000, est.ty / 1000, est.tz / 1000);
    const r = misturarX(est.T, tau, p.braco, p.kappa, fMax);
    const ctx = tela.ctx;
    tela.limpar();
    const cx = tela.largura / 2;
    const cy = tela.altura / 2 + 6;
    const escala = (Math.min(tela.largura, tela.altura) * 0.32) / (p.braco / Math.SQRT2);
    const tel = (x: number, y: number): [number, number] => [cx - y * escala, cy - x * escala];

    // braços e corpo
    ctx.strokeStyle = '#c9d1d9';
    ctx.lineWidth = 6;
    for (const m of motores) {
      const [x, y] = tel(m.posicao_B.x, m.posicao_B.y);
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(x, y);
      ctx.stroke();
    }
    ctx.fillStyle = '#3a3f44';
    ctx.fillRect(cx - 22, cy - 30, 44, 60);
    ctx.fillStyle = CORES.vermelho;
    ctx.fillRect(cx - 8, cy - 38, 16, 10);
    ctx.fillStyle = CORES.texto;
    ctx.font = '12px system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(t('frente (+x)', 'front (+x)'), cx, cy - 46 - 0.32 * escala * 0);

    const raio = Math.min(tela.largura, tela.altura) * 0.13;
    motores.forEach((m, i) => {
      const [x, y] = tel(m.posicao_B.x, m.posicao_B.y);
      const f = r.f[i] ?? 0;
      const frac = f / fMax;
      const ccw = m.sentido === 1;
      ctx.fillStyle = 'rgba(255,255,255,0.04)';
      ctx.beginPath();
      ctx.arc(x, y, raio, 0, 2 * Math.PI);
      ctx.fill();
      // anel proporcional ao empuxo
      ctx.strokeStyle = ccw ? CORES.azul : CORES.amarelo;
      ctx.lineWidth = 8;
      ctx.beginPath();
      ctx.arc(x, y, raio, -Math.PI / 2, -Math.PI / 2 + frac * 2 * Math.PI);
      ctx.stroke();
      // seta do sentido de giro
      ctx.lineWidth = 2;
      ctx.beginPath();
      const a0 = 0.3;
      const a1 = 2.2;
      ctx.arc(x, y, raio * 0.55, ccw ? -a0 : a0 + Math.PI, ccw ? -a1 : a1 + Math.PI, ccw);
      ctx.stroke();
      ctx.fillStyle = CORES.claro;
      ctx.font = 'bold 13px system-ui, sans-serif';
      ctx.fillText(`M${i + 1} ${ccw ? 'CCW' : 'CW'}`, x, y - 2);
      ctx.font = '12px system-ui, sans-serif';
      ctx.fillText(`${fmt(f * 1000, 1)} mN`, x, y + 14);
      if (frac > 0.999 || frac < 0.001) {
        ctx.fillStyle = CORES.vermelho;
        ctx.fillText(frac > 0.5 ? t('no máximo', 'at maximum') : t('desligado', 'off'), x, y + 30);
      }
    });

    const T = r.f.reduce((a, b) => a + b, 0);
    const efeito: string[] = [];
    if (est.tx > 0.05)
      efeito.push(
        t('rola para a direita (lado direito desce)', 'rolls right (right side goes down)'),
      );
    if (est.tx < -0.05) efeito.push(t('rola para a esquerda', 'rolls left'));
    if (est.ty > 0.05)
      efeito.push(
        t('arfa: abaixa o nariz (vai para a frente)', 'pitches nose down (moves forward)'),
      );
    if (est.ty < -0.05)
      efeito.push(t('arfa: levanta o nariz (vai para trás)', 'pitches nose up (moves backward)'));
    if (est.tz > 0.01)
      efeito.push(
        t(
          'guina para a esquerda (anti-horário visto de cima)',
          'yaws left (counterclockwise seen from above)',
        ),
      );
    if (est.tz < -0.01) efeito.push(t('guina para a direita', 'yaws right'));
    saida.innerHTML = `
      <div>${t('Empuxo total entregue:', 'Total thrust delivered:')} ${fmt(T * 1000, 1)} ${t('mN (pedido', 'mN (asked')} ${fmt(est.T * 1000, 1)}${t('; peso', ', weight')} ${fmt(peso * 1000, 1)} mN)</div>
      <div>${t('Efeito:', 'Effect:')} ${efeito.length ? efeito.join('; ') : t('só sobe/desce (sem torque)', 'only up/down (no torque)')}</div>
      <div>${t('Guinada atendida:', 'Yaw delivered:')} ${fmt(r.fracaoGuinada * 100, 0)} %${r.saturado ? t(' · <b class="aviso">mixer saturado: algo do pedido ficou de fora</b>', ' · <b class="aviso">mixer saturated: part of the request was dropped</b>') : ''}</div>`;
  }

  const lim = {
    tx: 2 * (p.braco / Math.SQRT2) * fMax * 1000,
    tz: 2 * p.kappa * fMax * 1000,
  };
  const mudar = (campo: 'T' | 'tx' | 'ty' | 'tz') => (v: number) => {
    est[campo] = v;
    desenhar();
  };
  const sl: Record<string, Slider> = {};
  sl.T = slider(controles, {
    rotulo: t('Empuxo total T', 'Total thrust T'),
    min: 0,
    max: 4 * fMax,
    passo: 0.001,
    valor: est.T,
    formato: (v) => `${fmt(v * 1000, 0)} mN`,
    aoMudar: mudar('T'),
  });
  sl.tx = slider(controles, {
    rotulo: t('Torque τx (rolagem)', 'Torque τx (roll)'),
    min: -lim.tx,
    max: lim.tx,
    passo: lim.tx / 100,
    valor: 0,
    formato: (v) => `${fmt(v, 2)} mN·m`,
    aoMudar: mudar('tx'),
  });
  sl.ty = slider(controles, {
    rotulo: t('Torque τy (arfagem)', 'Torque τy (pitch)'),
    min: -lim.tx,
    max: lim.tx,
    passo: lim.tx / 100,
    valor: 0,
    formato: (v) => `${fmt(v, 2)} mN·m`,
    aoMudar: mudar('ty'),
  });
  sl.tz = slider(controles, {
    rotulo: t('Torque τz (guinada)', 'Torque τz (yaw)'),
    min: -lim.tz,
    max: lim.tz,
    passo: lim.tz / 100,
    valor: 0,
    formato: (v) => `${fmt(v, 3)} mN·m`,
    aoMudar: mudar('tz'),
  });
  const botoes = el('div', 'botoes');
  controles.append(botoes);
  const definir = (v: Partial<typeof est>) => {
    for (const k of ['T', 'tx', 'ty', 'tz'] as const) sl[k]!.valor = v[k] ?? (k === 'T' ? peso : 0);
  };
  botao(botoes, t('Pairar', 'Hover'), () => definir({}));
  botao(botoes, t('Rolar à direita', 'Roll right'), () => definir({ tx: lim.tx * 0.2 }));
  botao(botoes, t('Nariz para baixo', 'Nose down'), () => definir({ ty: lim.tx * 0.2 }));
  botao(botoes, t('Guinar à esquerda', 'Yaw left'), () => definir({ tz: lim.tz * 0.4 }));
  botaoQuebrar(botoes, t('Pedir demais', 'Ask too much'), () =>
    definir({ T: 3.6 * fMax, tx: lim.tx * 0.5, tz: lim.tz * 0.8 }),
  );
  tela.aoRedimensionar = desenhar;
  desenhar();
}
