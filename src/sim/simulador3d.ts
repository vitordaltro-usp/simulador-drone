import { ControladorQuad, type ReferenciaPosicao } from '../control/cascata3d';
import {
  CONFIG_MANUAL_PADRAO,
  MANCHES_NEUTROS,
  referenciaAcro,
  referenciaAngulo,
  type ConfigManual,
  type Manches,
} from '../control/manual';
import { guinada, paraEuler } from '../core/quat';
import { vec3, ZERO, type Vec3 } from '../core/vec3';
import { aplicarChao3D } from '../physics/chao';
import type { NomeIntegrador } from '../physics/integradores';
import {
  CRAZYFLIE_3D,
  empuxoMaxMotor,
  empuxos,
  estadoInicialQuad,
  G,
  passoQuad,
  type EstadoQuad,
  type ParametrosQuad,
} from '../physics/quadricoptero';
import { voxelEmColisao, RAIO_COLISAO_CRAZYFLIE } from '../world/colisao';
import type { GradeVoxels, Indice3 } from '../world/gradeVoxels';
import { Missao, type Waypoint } from './missao';
import type { SeguidorTrajetoria } from './seguidorTrajetoria';

/**
 * Laço de simulação da Fase 2, sem navegador.
 *
 * Taxas (seção 3 do escopo, inspiradas no PX4):
 *   física + laço de taxa  500 Hz (passo base)
 *   laço de atitude        250 Hz (a cada 2 passos)
 *   laço de posição        100 Hz (a cada 5 passos)
 */
export const FREQ_FISICA_3D = 500;
export const DIVISOR_ATITUDE = 2;
export const DIVISOR_POSICAO_3D = 5;

/**
 * Modos de voo:
 *   posicao   autônomo: segue o alvo de posição ou a missão de waypoints
 *   angulo    manual "angle": manches → inclinação, guinada por taxa
 *   acro      manual "acro": manches → taxas angulares (dá para fazer flip)
 *   desarmado motores parados
 */
export type ModoVoo = 'posicao' | 'angulo' | 'acro' | 'desarmado';

export interface ConfigSimulador3D {
  /** parâmetros REAIS (física) */
  parametros: ParametrosQuad;
  /** parâmetros que o controlador acredita (modelo nominal) */
  parametrosControle: ParametrosQuad;
  integrador: NomeIntegrador;
  manual: ConfigManual;
}

export const CANAIS_3D = [
  't',
  'x',
  'y',
  'z',
  'xRef',
  'yRef',
  'zRef',
  'phi',
  'theta',
  'psi',
  'phiRef',
  'thetaRef',
  'psiRef',
  'p',
  'q',
  'r',
  'pRef',
  'qRef',
  'rRef',
  'f1',
  'f2',
  'f3',
  'f4',
  'fMax',
  'vel',
  'velRef',
] as const;
export type Canal3D = (typeof CANAIS_3D)[number];

const copiaParametros = (p: ParametrosQuad): ParametrosQuad => ({ ...p });

export class Simulador3D {
  readonly dt = 1 / FREQ_FISICA_3D;
  tempo = 0;
  passos = 0;
  estado: EstadoQuad;
  noChao = true;
  modo: ModoVoo = 'posicao';
  /** alvo do modo posição quando não há missão */
  alvo: ReferenciaPosicao = { pos_W: vec3(0, 0, 1), psi: 0 };
  /** missão de waypoints; quando existe, substitui o alvo */
  missao: Missao | null = null;
  /** trajetória suave da Fase 4; quando existe, substitui a missão e o alvo */
  trajetoria: SeguidorTrajetoria | null = null;
  manches: Manches = { ...MANCHES_NEUTROS };
  /** guinada de referência do modo ângulo (integrada a partir do manche) */
  psiRefManual = 0;
  readonly controle = new ControladorQuad();
  vento_W: Vec3 = ZERO;
  private empurrao_W: Vec3 = ZERO;
  private empurraoAte = 0;
  /**
   * Mundo VERDADEIRO de voxels (Fase 3), usado só pela física para detectar
   * colisão. O planejador nunca lê daqui; ele recebe o mapa de crença.
   */
  mundo: GradeVoxels | null = null;
  /** raio da esfera que envolve o drone, m */
  raioColisao = RAIO_COLISAO_CRAZYFLIE;
  /**
   * Primeira colisão desde o último reinício; o drone para (congela) quando
   * bate. `voxel` = bateu no mapa; `agente` = bateu num obstáculo dinâmico (Fase 5).
   */
  colisao: { tempo: number; pos_W: Vec3; voxel: Indice3 | null; agente?: number } | null = null;

  constructor(
    public config: ConfigSimulador3D = {
      parametros: copiaParametros(CRAZYFLIE_3D),
      parametrosControle: copiaParametros(CRAZYFLIE_3D),
      integrador: 'rk4',
      manual: { ...CONFIG_MANUAL_PADRAO },
    },
    inicial: EstadoQuad = estadoInicialQuad(),
  ) {
    this.estado = inicial;
    this.noChao = inicial.pos_W.z <= 0;
  }

  reiniciar(inicial: EstadoQuad = estadoInicialQuad()): void {
    this.estado = inicial;
    this.tempo = 0;
    this.passos = 0;
    this.noChao = inicial.pos_W.z <= 0;
    this.empurrao_W = ZERO;
    this.colisao = null;
    this.psiRefManual = guinada(inicial.q_WB);
    this.controle.reiniciar();
    this.missao?.reiniciar();
    this.trajetoria?.reiniciar();
  }

  /** Troca de modo sem solavanco: o modo ângulo começa no rumo atual. */
  mudarModo(modo: ModoVoo): void {
    if (modo === this.modo) return;
    this.modo = modo;
    this.psiRefManual = guinada(this.estado.q_WB);
    if (modo === 'posicao' && !this.missao && !this.trajetoria) {
      this.alvo = { pos_W: this.estado.pos_W, psi: this.psiRefManual };
    }
    this.controle.reiniciar();
  }

  definirMissao(pontos: Waypoint[] | Missao | null): void {
    this.missao = pontos === null || pontos instanceof Missao ? pontos : new Missao(pontos);
    if (this.missao) this.trajetoria = null;
  }

  definirTrajetoria(seguidor: SeguidorTrajetoria | null): void {
    this.trajetoria = seguidor;
    if (seguidor) this.missao = null;
  }

  /** Força externa constante por `duracao` s (um "tapa" no drone). */
  empurrar(forca_W: Vec3, duracao: number): void {
    this.empurrao_W = forca_W;
    this.empurraoAte = this.tempo + duracao;
  }

  /** Referência que o laço de posição está seguindo agora. */
  get referenciaAtual(): ReferenciaPosicao {
    if (this.trajetoria) return this.trajetoria.referencia;
    const wp = this.missao?.atual;
    return wp ? { pos_W: wp.pos_W, psi: wp.psi } : this.alvo;
  }

  private empuxoHoverNominal(): number {
    return this.config.parametrosControle.massa * G;
  }

  private empuxoMaxNominal(): number {
    return 4 * empuxoMaxMotor(this.config.parametrosControle);
  }

  passo(): void {
    // Depois de bater, o drone fica parado onde bateu (não é um modelo de impacto).
    if (this.colisao) return;
    const p = this.config.parametros;
    const pc = this.config.parametrosControle;
    const c = this.controle;
    const dt = this.dt;

    if (this.modo === 'desarmado') {
      c.desarmar();
    } else {
      // Laços externos, cada um na sua taxa.
      if (this.passos % DIVISOR_POSICAO_3D === 0) {
        const dtPos = dt * DIVISOR_POSICAO_3D;
        if (this.modo === 'posicao') {
          if (this.trajetoria) {
            this.trajetoria.atualizar(this.tempo, this.estado.pos_W, this.estado.vel_W);
          } else {
            this.missao?.atualizar(this.estado.pos_W, this.estado.vel_W, dtPos);
          }
          c.atualizarPosicao(this.estado, this.referenciaAtual, pc, dtPos);
        } else if (this.modo === 'angulo') {
          const r = referenciaAngulo(
            this.manches,
            this.psiRefManual,
            dtPos,
            this.empuxoHoverNominal(),
            this.empuxoMaxNominal(),
            this.config.manual,
          );
          this.psiRefManual = r.psiRef;
          c.definirAtitude(r.qRef_WB, r.T);
        }
      }
      if (this.passos % DIVISOR_ATITUDE === 0) {
        if (this.modo === 'acro') {
          const r = referenciaAcro(
            this.manches,
            this.empuxoHoverNominal(),
            this.empuxoMaxNominal(),
            this.config.manual,
          );
          c.definirTaxa(r.omegaRef_B, r.T);
        } else {
          c.atualizarAtitude(this.estado);
        }
      }
      c.atualizarTaxa(this.estado, pc, dt);
    }

    if (this.tempo >= this.empurraoAte) this.empurrao_W = ZERO;
    const novo = passoQuad(
      this.config.integrador,
      this.estado,
      { omegaCmd: c.comandos.omegaCmd, forcaExterna_W: this.empurrao_W, vento_W: this.vento_W },
      p,
      dt,
    );
    const chao = aplicarChao3D(novo);
    this.estado = chao.estado;
    this.noChao = chao.noChao;
    this.tempo += dt;
    this.passos++;

    if (this.mundo) {
      const voxel = voxelEmColisao(this.mundo, this.estado.pos_W, this.raioColisao);
      if (voxel) this.registrarColisao(voxel);
    }
  }

  /** Marca a colisão e desarma (usado também pela Fase 5 para os agentes). */
  registrarColisao(voxel: Indice3 | null, agente?: number): void {
    if (this.colisao) return;
    this.colisao = {
      tempo: this.tempo,
      pos_W: this.estado.pos_W,
      voxel,
      ...(agente === undefined ? {} : { agente }),
    };
    this.modo = 'desarmado';
    this.controle.desarmar();
  }

  avancar(n: number): void {
    for (let i = 0; i < n; i++) this.passo();
  }

  amostra(): Record<Canal3D, number> {
    const s = this.estado;
    const c = this.controle.comandos;
    const e = paraEuler(s.q_WB);
    const eRef = paraEuler(c.qRef_WB);
    const refCompleta = this.referenciaAtual;
    const ref = refCompleta.pos_W;
    const vr = refCompleta.vel_W;
    const f = empuxos(s.motores, this.config.parametros);
    return {
      t: this.tempo,
      x: s.pos_W.x,
      y: s.pos_W.y,
      z: s.pos_W.z,
      xRef: ref.x,
      yRef: ref.y,
      zRef: ref.z,
      phi: e.phi,
      theta: e.theta,
      psi: e.psi,
      phiRef: eRef.phi,
      thetaRef: eRef.theta,
      psiRef: eRef.psi,
      p: s.omega_B.x,
      q: s.omega_B.y,
      r: s.omega_B.z,
      pRef: c.omegaRef_B.x,
      qRef: c.omegaRef_B.y,
      rRef: c.omegaRef_B.z,
      f1: f[0],
      f2: f[1],
      f3: f[2],
      f4: f[3],
      fMax: empuxoMaxMotor(this.config.parametros),
      vel: Math.hypot(s.vel_W.x, s.vel_W.y, s.vel_W.z),
      velRef: vr ? Math.hypot(vr.x, vr.y, vr.z) : 0,
    };
  }
}

/** Missão de demonstração: um quadrado a 1 m de altura, virando o nariz para cada ponto. */
export function missaoQuadrado(lado = 2, altura = 1): Waypoint[] {
  const h = lado / 2;
  const cantos: [number, number][] = [
    [h, -h],
    [h, h],
    [-h, h],
    [-h, -h],
  ];
  return [
    { pos_W: vec3(0, 0, altura), psi: 0 },
    ...cantos.map(([x, y], i) => {
      const [xa, ya] = i === 0 ? [0, 0] : (cantos[i - 1] ?? [0, 0]);
      return { pos_W: vec3(x, y, altura), psi: Math.atan2(y - ya, x - xa) };
    }),
  ];
}
