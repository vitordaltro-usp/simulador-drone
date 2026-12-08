/**
 * Integradores de passo fixo (decisão D3). Os dois recebem a derivada
 * f(x) = ẋ com a entrada já "congelada" durante o passo (segurador de ordem zero).
 *
 * O vetor de estado deve estar na ordem [posições..., velocidades...], com a
 * derivada das posições igual às velocidades. É o caso do drone planar.
 */

export type Derivada = (x: readonly number[]) => number[];

export type NomeIntegrador = 'euler-semi-implicito' | 'rk4';

/**
 * Euler semi-implícito (simplético): atualiza a velocidade primeiro e usa a
 * velocidade NOVA para atualizar a posição.
 *
 *   v ← v + a(x) · dt
 *   q ← q + v · dt
 *
 * Erro de 1ª ordem, mas conserva bem a energia em sistemas oscilatórios
 * (o Euler explícito comum faz a energia crescer e "explode").
 */
export function passoEulerSemiImplicito(x: readonly number[], f: Derivada, dt: number): number[] {
  const n = x.length / 2;
  const dx = f(x);
  const novo = x.slice();
  for (let i = 0; i < n; i++) {
    const v = (x[n + i] ?? 0) + (dx[n + i] ?? 0) * dt;
    novo[n + i] = v;
    novo[i] = (x[i] ?? 0) + v * dt;
  }
  return novo;
}

/**
 * Runge-Kutta clássico de 4ª ordem: avalia a derivada em quatro pontos do
 * passo e faz uma média ponderada. Erro de 4ª ordem: dividir o dt por 2
 * divide o erro por ~16.
 */
export function passoRK4(x: readonly number[], f: Derivada, dt: number): number[] {
  const soma = (a: readonly number[], b: readonly number[], h: number) =>
    a.map((ai, i) => ai + (b[i] ?? 0) * h);
  const k1 = f(x);
  const k2 = f(soma(x, k1, dt / 2));
  const k3 = f(soma(x, k2, dt / 2));
  const k4 = f(soma(x, k3, dt));
  return x.map(
    (xi, i) => xi + (dt / 6) * ((k1[i] ?? 0) + 2 * (k2[i] ?? 0) + 2 * (k3[i] ?? 0) + (k4[i] ?? 0)),
  );
}

export function passo(
  nome: NomeIntegrador,
  x: readonly number[],
  f: Derivada,
  dt: number,
): number[] {
  return nome === 'rk4' ? passoRK4(x, f, dt) : passoEulerSemiImplicito(x, f, dt);
}
