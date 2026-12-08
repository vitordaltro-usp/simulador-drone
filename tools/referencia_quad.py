"""Solução de referência do quadricóptero 6-DOF com SciPy (escopo, seção 9).

Implementação INDEPENDENTE da do TypeScript: usa matriz de rotação montada a
partir do quatérnio e escreve o mixer como matriz, em vez das funções de
src/core. Se as duas concordarem, é pouco provável que as duas tenham o mesmo
erro de sinal.

Uso:  python3 tools/referencia_quad.py  >  tests/fixtures/referencia_quad.json
Requer numpy e scipy.
"""

import json

import numpy as np
from scipy.integrate import solve_ivp

G = 9.81
M = 0.027
J = np.diag([1.395e-5, 1.436e-5, 2.173e-5])
L = 0.046
W_MAX = 6545.0
KF = 0.148 / W_MAX**2
KAPPA = 0.005964552
TAU_M = 0.02
C_ARRASTO = np.array([0.015, 0.015, 0.017])

d = L / np.sqrt(2)
# Linhas: T, tau_x, tau_y, tau_z ; colunas: M1..M4 (PX4 Quad X)
MIX = np.array([
    [1, 1, 1, 1],
    [-d, d, d, -d],
    [-d, d, -d, d],
    [-KAPPA, -KAPPA, KAPPA, KAPPA],
])


def rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def omega_mat(w):
    """q̇ = ½ Ω(ω) q para ω no corpo (Hamilton, q ⊗ (0, ω))."""
    p, q, r = w
    return np.array([
        [0, -p, -q, -r],
        [p, 0, r, -q],
        [q, -r, 0, p],
        [r, q, -p, 0],
    ])


def derivada(_t, x, w_cmd, vento):
    v = x[3:6]
    q = x[6:10]
    w = x[10:13]
    rot_speed = x[13:17]
    R = rot(q / np.linalg.norm(q))
    f = KF * rot_speed**2
    T, tx, ty, tz = MIX @ f
    tau = np.array([tx, ty, tz])
    v_rel_b = R.T @ (v - vento)
    forca_b = np.array([0, 0, T]) - C_ARRASTO * v_rel_b
    acel = np.array([0, 0, -G]) + R @ forca_b / M
    alfa = np.linalg.solve(J, tau - np.cross(w, J @ w))
    qd = 0.5 * omega_mat(w) @ q
    md = (np.clip(w_cmd, 0, W_MAX) - rot_speed) / TAU_M
    return np.concatenate([v, acel, qd, alfa, md])


def caso(nome, x0, w_cmd, vento, duracao):
    t_amostras = np.linspace(0, duracao, 11)
    sol = solve_ivp(
        derivada, (0, duracao), x0, args=(np.array(w_cmd), np.array(vento)),
        method="DOP853", rtol=1e-11, atol=1e-12, t_eval=t_amostras,
    )
    assert sol.success
    return {
        "nome": nome,
        "x0": [float(v) for v in x0],
        "omegaCmd": [float(v) for v in w_cmd],
        "vento": [float(v) for v in vento],
        "t": sol.t.tolist(),
        "x": sol.y.T.tolist(),
    }


if __name__ == "__main__":
    w_hover = np.sqrt(M * G / 4 / KF)
    q0 = np.array([np.cos(0.1), np.sin(0.1) * 0.6, np.sin(0.1) * 0.8, 0.0])
    casos = [
        # motores desiguais: rola, arfa e guina ao mesmo tempo, partindo inclinado e em movimento
        caso(
            "manobra",
            np.concatenate([[0, 0, 5], [0.5, -0.3, 0.2], q0, [1.0, -2.0, 0.5], [w_hover] * 4]),
            [w_hover * 1.02, w_hover * 0.99, w_hover * 1.0, w_hover * 0.985],
            [1.0, 0.5, 0.0],
            1.0,
        ),
        # partida dos motores do zero (testa o atraso de 1ª ordem)
        caso(
            "partida",
            np.concatenate([[0, 0, 0], [0, 0, 0], [1, 0, 0, 0], [0, 0, 0], [0] * 4]),
            [W_MAX * 0.8] * 4,
            [0, 0, 0],
            0.5,
        ),
    ]
    print(json.dumps({"gerado_por": "tools/referencia_quad.py", "casos": casos}, indent=1))
