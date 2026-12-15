#!/usr/bin/env python3
"""30 (prueba final de Pablo): cinemática del brazo con el BALANCÍN DE 95 MM (pivote del antebrazo 40 -> 95 mm, biela
350 mm: casi un paralelogramo 1:1). Independiente de 20: no importa nada de otra carpeta.

Modelo (análisis del 15/12 sobre el modelo medido de 20, video del 11/11 y biela del 30/11):
    brazo      a2 = 120,684 - 1,0288·q2 - 0,0934·q3          (° desde la horizontal; igual que hoy: lo mueve J2)
    antebrazo  a3 = -(0,851·q3 + 0,133·q2)                   (paralelo a la manivela de J3: 1:1; en (0, 0) horizontal)
    codo       a3 - a2  (ángulo de transmisión μ = 180 + codo; se exige μ >= 20°, o sea codo >= -160°)
    punta      = muñeca + (174 mm afuera, 31 mm arriba)     (la pinza queda horizontal)
Franja (μ >= 20°): q3 <= 53 + 1,17·q2 (la misma recta que FRANJA_ARRIBA de include/config.h). El borde de abajo
(punto muerto del cuatro barras viejo) desaparece. ESTIMADO: confirmar con el joystick y calibrar la punta con video
(o con el bloque M de esta prueba) apenas se monte la pieza.

Marco del robot (como 20): origen en el eje de J1 a la altura de la tapa; x a la derecha del robot, y adelante, z
arriba; J1 real 0 = hacia -x (izquierda), 90 = al frente.

Uso:
    python3 tools/cinematica95.py directa 30 67 50
    python3 tools/cinematica95.py inversa -485 280 155
"""
import argparse
import math

import numpy as np

# ---- geometría (mm)
L2 = 350.22
L3 = 328.58
PINZA = (174.05, 31.17)          # muñeca -> punta en el plano (afuera, arriba)
H_HOMBRO = 165.0
C2 = (120.684, -1.0288, -0.0934)  # a2 = C2[0] + C2[1]·q2 + C2[2]·q3
K3 = (0.851, 0.133)               # a3 = -(K3[0]·q3 + K3[1]·q2)
CODO_MIN = -160.0                 # μ >= 20°
CODO_MAX = -20.0

# ---- límites (grados del encoder; con los márgenes del firmware: MARGEN_LIMITE 3°, MARGEN_FRANJA 1°)
Q1_LIM = (3.0, 108.0)
Q2_LIM = (3.0, 80.0)
Q3_LIM = (3.0, 122.0)            # J3 limPos 125 en config.h
FRANJA_A, FRANJA_B = 53.0, 1.17   # q3 <= A + B·q2
MARGEN_FRANJA = 1.0

# ---- entorno (de 20, tapa en T, mástil)
CAJA_Y = (-90.0, 310.0)
CAJA_Y_ANCHA = 80.0
CAJA_X_ANCHA = (-120.0, 280.0)
CAJA_X_ANGOSTA = (-90.0, 250.0)
CAJA_ALTO = 230.0
MASTIL = (300.0, 240.0, 25.0)
MARGEN = 30.0

# J1: encoder -> ángulo real (20: cero corrido 2,8°, escala 90 / 83,3)
Q1_CERO_REAL = 2.8
Q1_ESCALA_REAL = 90.0 / (86.1 - 2.8)

REPOSO = (3.0, 14.0, 35.0)        # misma punta que el reposo de hoy (mv 3 17 4)
CANASTA = (130.0, 44.0, 98.0)     # soltar (J2 44, J3 98: μ ~25°)


def q1_real(q1):
    return (q1 - Q1_CERO_REAL) * Q1_ESCALA_REAL


def q1_encoder(real):
    return real / Q1_ESCALA_REAL + Q1_CERO_REAL


def angulos(q2, q3):
    a2 = C2[0] + C2[1] * q2 + C2[2] * q3
    a3 = -(K3[0] * q3 + K3[1] * q2)
    return a2, a3


def plano(q2, q3):
    """(q2, q3) -> punta, codo y muñeca en (r, z) desde el eje del hombro."""
    a2, a3 = (math.radians(a) for a in angulos(q2, q3))
    codo = np.array([L2 * math.cos(a2), L2 * math.sin(a2)])
    mun = codo + L3 * np.array([math.cos(a3), math.sin(a3)])
    return mun + np.array(PINZA), codo, mun


def al_robot(q1, rz):
    a = math.radians(q1_real(q1))
    return np.array([-rz[0] * math.cos(a), rz[0] * math.sin(a), H_HOMBRO + rz[1]])


def directa(q1, q2, q3):
    """grados del encoder -> punta (x, y, z) y [base, codo, muñeca, punta] en el marco del robot."""
    p, codo, mun = plano(q2, q3)
    return al_robot(q1, p), [al_robot(q1, (0.0, 0.0)), al_robot(q1, codo), al_robot(q1, mun), al_robot(q1, p)]


def q3_max_franja(q2):
    return FRANJA_A + FRANJA_B * q2


def sobre_la_tapa(x, y, margen=0.0):
    if CAJA_Y[0] - margen <= y <= CAJA_Y_ANCHA + margen and CAJA_X_ANGOSTA[0] - margen <= x <= CAJA_X_ANGOSTA[1] + margen:
        return True
    return CAJA_Y_ANCHA - margen <= y <= CAJA_Y[1] + margen and CAJA_X_ANCHA[0] - margen <= x <= CAJA_X_ANCHA[1] + margen


def choques(puntos, paso=10.0):
    m = set()
    for a, b in zip(puntos[:-1], puntos[1:]):
        n = max(2, int(np.linalg.norm(b - a) / paso))
        for t in np.linspace(0, 1, n):
            x, y, z = a + t * (b - a)
            if sobre_la_tapa(x, y, MARGEN) and z < MARGEN and math.hypot(x, y) > 120:
                m.add("choca con la caja")
            if math.hypot(x - MASTIL[0], y - MASTIL[1]) < MASTIL[2] + MARGEN:
                m.add("choca con el mástil")
            if z < -CAJA_ALTO + MARGEN:
                m.add("choca con el piso")
    return sorted(m)


def problemas(q1, q2, q3, choque=True):
    m = []
    for n, q, (lo, hi) in (("J1", q1, Q1_LIM), ("J2", q2, Q2_LIM), ("J3", q3, Q3_LIM)):
        if not lo - 1e-6 <= q <= hi + 1e-6:
            m.append(f"{n} = {q:.1f}° fuera de [{lo:.0f}, {hi:.1f}]")
    if q3 > q3_max_franja(q2) - MARGEN_FRANJA:
        m.append(f"franja: con J2 en {q2:.1f}°, J3 hasta {q3_max_franja(q2) - MARGEN_FRANJA:.1f}°")
    a2, a3 = angulos(q2, q3)
    if not CODO_MIN <= a3 - a2 <= CODO_MAX:
        m.append(f"codo {a3 - a2:.0f}° (μ < 20°)")
    if choque:
        m += choques(directa(q1, q2, q3)[1])
    return m


def inversa(x, y, z, tol=0.5):
    """punta (x, y, z) mm -> (q1, q2, q3) del encoder, o (None, motivos)."""
    r = math.hypot(x, y)
    q1 = q1_encoder(math.degrees(math.atan2(y, -x)))
    obj = np.array([r, z - H_HOMBRO])
    mejor = None
    for q2 in np.arange(Q2_LIM[0], Q2_LIM[1] + 0.1, 2.0):
        for q3 in np.arange(Q3_LIM[0], Q3_LIM[1] + 0.1, 2.0):
            e = np.linalg.norm(plano(q2, q3)[0] - obj)
            if mejor is None or e < mejor[0]:
                mejor = (e, q2, q3)
    q = np.array(mejor[1:], float)
    for _ in range(30):
        f = plano(*q)[0] - obj
        if np.linalg.norm(f) < 1e-3:
            break
        J = np.column_stack([(plano(q[0] + h[0], q[1] + h[1])[0] - plano(*q)[0]) / 1e-3 for h in ((1e-3, 0), (0, 1e-3))])
        q = q - np.linalg.solve(J, f)
    err = float(np.linalg.norm(plano(*q)[0] - obj))
    if err > tol:
        return None, [f"no llega: la punta queda a {err:.0f} mm (fuera del alcance)"]
    return (q1, float(q[0]), float(q[1])), problemas(q1, float(q[0]), float(q[1]))


def camino_libre(s, o, paso=1.0):
    """Camino de un mv (recta en J2/J3, J1 con su propia duración) dentro de límites/franja y sin choques para
    cualquier J1 entre s y o. Con la franja recta (convexa) la recta en (q2, q3) nunca la cruza."""
    m = set()
    n = max(2, int(max(abs(a - b) for a, b in zip(s, o)) / paso) + 1)
    j1s = np.linspace(s[0], o[0], max(2, int(abs(o[0] - s[0]) / 5) + 2))
    for t in np.linspace(0, 1, n):
        q2, q3 = s[1] + t * (o[1] - s[1]), s[2] + t * (o[2] - s[2])
        for p in problemas(s[0], q2, q3, choque=False):
            if "J1" not in p:
                m.add(p)
        for q1 in j1s:
            m.update(choques(directa(q1, q2, q3)[1], paso=20.0))
    return sorted(m)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("modo", choices=("directa", "inversa"))
    ap.add_argument("v", nargs=3, type=float)
    a = ap.parse_args()
    if a.modo == "directa":
        p, pts = directa(*a.v)
        a2, a3 = angulos(a.v[1], a.v[2])
        print(f"punta x {p[0]:.1f} y {p[1]:.1f} z {p[2]:.1f} mm (r {math.hypot(p[0], p[1]):.0f}); codo {a3 - a2:.1f}°")
        print("problemas:", problemas(*a.v) or "ninguno")
    else:
        q, m = inversa(*a.v)
        print("q:", None if q is None else [round(v, 2) for v in q], "| problemas:", m or "ninguno")
        if q:
            print(f"mv {q[0]:.2f} {q[1]:.2f} {q[2]:.2f}")


if __name__ == "__main__":
    main()
