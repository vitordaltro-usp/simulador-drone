import {
  BoxGeometry,
  CylinderGeometry,
  Group,
  Mesh,
  MeshStandardMaterial,
  type Object3D,
} from 'three';

/**
 * Modelo visual (placeholder) do quadricóptero em X.
 *
 * Todas as medidas estão no referencial do CORPO, FLU (x frente, y esquerda,
 * z cima), em metros. O grupo devolvido deve ficar dentro de um pai em ENU.
 *
 * Numeração e sentido de giro seguem docs/convencoes.md (padrão PX4 "Quad X"),
 * vistos de cima:
 *   1: frente-direita  CCW      3: frente-esquerda CW
 *   2: trás-esquerda   CCW      4: trás-direita    CW
 */

export const BRACO_VISUAL = 0.12; // m, do centro ao eixo do motor (apenas visual)
const BRACO = BRACO_VISUAL;
const D = BRACO * Math.SQRT1_2;

export type SentidoGiro = 'CW' | 'CCW';

export interface MotorVisual {
  numero: 1 | 2 | 3 | 4;
  posicao_B: readonly [x: number, y: number, z: number];
  sentido: SentidoGiro;
}

export const MOTORES: readonly MotorVisual[] = [
  { numero: 1, posicao_B: [D, -D, 0], sentido: 'CCW' },
  { numero: 2, posicao_B: [-D, D, 0], sentido: 'CCW' },
  { numero: 3, posicao_B: [D, D, 0], sentido: 'CW' },
  { numero: 4, posicao_B: [-D, -D, 0], sentido: 'CW' },
];

const COR_CW = 0xffb224;
const COR_CCW = 0x00a2c7;

export interface DroneVisual {
  raiz: Group;
  /**
   * Gira as hélices (só efeito visual), no sentido correto de cada motor.
   * `velocidades` (rad/s, M1–M4) é opcional; sem ela, giram devagar e iguais.
   */
  girarHelices(dt: number, velocidades?: readonly number[]): void;
}

export function criarDroneVisual(): DroneVisual {
  const raiz = new Group();
  const cinza = new MeshStandardMaterial({ color: 0x3a3f44, roughness: 0.6 });

  const corpo = new Mesh(new BoxGeometry(0.07, 0.05, 0.025), cinza);
  raiz.add(corpo);

  // Nariz vermelho em +x do corpo (frente).
  const nariz = new Mesh(
    new BoxGeometry(0.03, 0.015, 0.015),
    new MeshStandardMaterial({ color: 0xe5484d }),
  );
  nariz.position.set(0.045, 0, 0);
  raiz.add(nariz);

  const helices: { obj: Object3D; sinal: number }[] = [];

  for (const m of MOTORES) {
    const [x, y, z] = m.posicao_B;

    const braco = new Mesh(new BoxGeometry(BRACO, 0.008, 0.006), cinza);
    braco.position.set(x / 2, y / 2, 0);
    braco.rotation.z = Math.atan2(y, x);
    raiz.add(braco);

    // CylinderGeometry tem eixo em y; giramos para o eixo z do corpo.
    const motor = new Mesh(new CylinderGeometry(0.01, 0.01, 0.02, 16), cinza);
    motor.rotation.x = Math.PI / 2;
    motor.position.set(x, y, z + 0.01);
    raiz.add(motor);

    const suporte = new Group();
    suporte.position.set(x, y, z + 0.022);
    const helice = new Mesh(
      new BoxGeometry(0.1, 0.01, 0.002),
      new MeshStandardMaterial({ color: m.sentido === 'CW' ? COR_CW : COR_CCW }),
    );
    suporte.add(helice);
    raiz.add(suporte);
    // CCW visto de cima = rotação positiva em torno de +z (regra da mão direita).
    helices.push({ obj: suporte, sinal: m.sentido === 'CCW' ? 1 : -1 });
  }

  const VEL_VISUAL = 25; // rad/s, lento o bastante para ver o sentido

  return {
    raiz,
    girarHelices(dt, velocidades) {
      helices.forEach((h, i) => {
        // A hélice real gira a milhares de rad/s; na tela isso vira um borrão
        // parado. Uma fração da velocidade real, limitada, ainda mostra quem
        // está mais rápido e o sentido de giro.
        const w = velocidades ? Math.min((velocidades[i] ?? 0) * 0.01, 60) : VEL_VISUAL;
        h.obj.rotation.z += h.sinal * w * dt;
      });
    },
  };
}
