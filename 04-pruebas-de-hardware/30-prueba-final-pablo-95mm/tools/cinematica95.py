#!/usr/bin/env python3
"""30 (prueba final de Pablo): cinemática del brazo con el BALANCÍN DE 95 MM (pivote del antebrazo 40 -> 95 mm, biela
350 mm: casi un paralelogramo 1:1). Independiente de 20: no importa nada de otra carpeta.

Modelo (análisis del 15/12 sobre el modelo medido de 20, video del 11/11 y biela del 30/11):
    brazo      a2 = 120,684 - 1,0288·q2 - 0,0934·q3          (° desde la horizontal; igual que hoy: lo mueve J2)
    antebrazo  a3 = -(0,851·q3 + 0,133·q2)                   (paralelo a la manivela de J3: 1:1; en (0, 0) horizontal)
    codo       a3 - a2  (ángulo entre eslabones = 180 + codo; CAD: 34,82° a 156,5°)
    punta      = muñeca + (174 mm afuera, 31 mm arriba)     (la pinza queda horizontal)
Franja (CAD 15/12: ángulo entre eslabones 34,82° a 156,5°, SIN VERIFICAR): q3 <= 32,334 + 1,1824·q2 (FRANJA_ARRIBA de include/config.h la redondea hacia
abajo). El borde de abajo (punto muerto del cuatro barras viejo) desaparece. Los límites, la franja, la caja y la zona
plegada se LEEN de include/config.h: Python y el ESP32 aplican las mismas reglas. ESTIMADO: confirmar con el joystick y calibrar la punta con video
(o con el bloque M de esta prueba) apenas se monte la pieza.

Marco del robot (como 20): origen en el eje de J1 a la altura de la tapa; x a la derecha del robot, y adelante, z
arriba; J1 real 0 = hacia -x (izquierda), 90 = al frente.

Uso:
    python3 tools/cinematica95.py directa 30 67 50
    python3 tools/cinematica95.py inversa -485 280 155
"""
import argparse
import math
import re
from pathlib import Path

import numpy as np

# ---- geometría (mm)
L2 = 350.22
L3 = 328.58
PINZA = (174.05, 31.17)          # muñeca -> punta en el plano (afuera, arriba)
H_HOMBRO = 165.0
C2 = (120.684, -1.0288, -0.0934)  # a2 = C2[0] + C2[1]·q2 + C2[2]·q3
K3 = (0.851, 0.133)               # a3 = -(K3[0]·q3 + K3[1]·q2)
# ángulo entre brazo y antebrazo = 180 + a3 - a2. CAD del 15/12 (SolidWorks, SIN VERIFICAR): de 34,82° a 156,5°
ANG_MIN, ANG_MAX = 34.82, 156.5
CODO_MIN = ANG_MIN - 180.0        # -145,18 (antes -160: μ >= 20°)
CODO_MAX = ANG_MAX - 180.0        # -23,5 (antes -20)

# ---- límites y restricciones: se LEEN de include/config.h de esta carpeta (los mismos números que usa el firmware:
# límites con MARGEN_LIMITE, FRANJA_ARRIBA, CAJA_ARRIBA, CAJA_J1_MIN, zona plegada SOLTAR_*, J1_MAX_NORMAL,
# APROX_GRADOS, tolPos). Así Python no puede aprobar algo que el ESP32 rechaza, ni al revés.
CONFIG_H = Path(__file__).absolute().parent.parent / "include" / "config.h"


def _leer_config(ruta=CONFIG_H):
    txt = re.sub(r"//[^\n]*", "", Path(ruta).read_text())   # sin comentarios

    def f(nombre):
        m = re.search(r"\b" + nombre + r"\s*=\s*(-?[\d.]+)f?\s*[,;]", txt)
        if not m:
            raise SystemExit(f"{ruta}: no encuentro {nombre}")
        return float(m.group(1))

    def tabla(nombre):
        m = re.search(nombre + r"\[\]\s*=\s*\{(.*?)\};", txt, re.S)
        if not m:
            raise SystemExit(f"{ruta}: no encuentro la tabla {nombre}")
        pts = [(float(a), float(b)) for a, b in re.findall(r"\{\s*(-?[\d.]+)f?\s*,\s*(-?[\d.]+)f?\s*\}", m.group(1))]
        return np.array(pts, float)

    def arreglo(nombre):
        m = re.search(nombre + r"\[3\]\s*=\s*\{([^}]*)\}", txt)
        if not m:
            raise SystemExit(f"{ruta}: no encuentro {nombre}")
        v = [x.strip() for x in m.group(1).split(",")]
        return [x == "true" if x in ("true", "false") else float(x.rstrip("f")) for x in v]

    cfg = {}
    for j in ("J1", "J2", "J3"):
        m = re.search(r"CFG_" + j + r"\s*=\s*\{(.*?)\};", txt, re.S)
        lineas = [l.strip() for l in m.group(1).splitlines() if l.strip()]
        lim = next(l for l in lineas if re.fullmatch(r"-?[\d.]+f,\s*-?[\d.]+f,\s*-?[\d.]+f,", l))
        tol = next(l for l in lineas if re.fullmatch(r"(-?[\d.]+f,\s*){6}\d+,", l))
        cfg[j] = {"lim": tuple(float(v.strip().rstrip("f")) for v in lim.split(",")[:2]),
                  "tolPos": float(tol.split(",")[4].strip().rstrip("f"))}
    c = {n: f(n) for n in ("MARGEN_LIMITE", "MARGEN_FRANJA", "MARGEN_CAMINO", "Q2_MENOS_Q3_MAX", "Q2_MENOS_Q3_DESTINO",
                           "CAJA_J1_MIN", "SOLTAR_Q2_MIN", "SOLTAR_Q2_MAX", "SOLTAR_Q3_MIN", "SOLTAR_Q3_MAX",
                           "J1_MAX_NORMAL", "HOMING_RETROCESO", "HOMING_RETROCESO_J2", "HOMING_RETROCESO_J3",
                           "HOMING_Q2_MAX_ARRANQUE", "HOMING_TOL_SIN_FIRME")}
    c.update(FRANJA_ARRIBA=tabla("FRANJA_ARRIBA"), FRANJA_ABAJO=tabla("FRANJA_ABAJO"), CAJA_ARRIBA=tabla("CAJA_ARRIBA"),
             APROX_GRADOS=arreglo("APROX_GRADOS"), APROX_MISMO_SENTIDO=arreglo("APROX_MISMO_SENTIDO"), CFG=cfg)
    return c


def _revisar_config(c):
    """La lectura con expresiones regulares depende del formato de config.h: si algo salió raro, no seguir."""
    mal = []
    for j, d in c["CFG"].items():
        lo, hi = d["lim"]
        if not (0 <= lo < hi <= 200) or not 0 < d["tolPos"] < 2:
            mal.append(f"{j}: límites {d['lim']} / tolPos {d['tolPos']}")
    for t in ("FRANJA_ARRIBA", "CAJA_ARRIBA", "FRANJA_ABAJO"):
        x = c[t][:, 0]
        if len(x) < 1 or np.any(np.diff(x) <= 0):
            mal.append(f"{t}: tabla vacía o J2 no creciente")
    if len(c["APROX_GRADOS"]) != 3 or len(c["APROX_MISMO_SENTIDO"]) != 3:
        mal.append("APROX_GRADOS / APROX_MISMO_SENTIDO")
    if not c["SOLTAR_Q2_MIN"] < c["SOLTAR_Q2_MAX"]:
        mal.append("SOLTAR_Q2_MIN/MAX")
    if mal:
        raise SystemExit(f"{CONFIG_H}: lectura dudosa ({'; '.join(mal)}): revisar el formato de config.h")
    return c


CFG = _revisar_config(_leer_config())
ML = CFG["MARGEN_LIMITE"]
LIM = [CFG["CFG"][j]["lim"] for j in ("J1", "J2", "J3")]        # límites propios (sin margen)
TOLPOS = [CFG["CFG"][j]["tolPos"] for j in ("J1", "J2", "J3")]
Q1_LIM = (LIM[0][0] + ML, CFG["J1_MAX_NORMAL"] - ML)            # J1 con el brazo NO plegado (hasta 108)
Q1_LIM_PLEGADO = (LIM[0][0] + ML, LIM[0][1] - ML)               # J1 con el brazo plegado (hasta 130)
Q2_LIM = (LIM[1][0] + ML, LIM[1][1] - ML)
Q3_LIM = (LIM[2][0] + ML, LIM[2][1] - ML)
MARGEN_FRANJA = CFG["MARGEN_FRANJA"]
MARGEN_CAMINO = CFG["MARGEN_CAMINO"]
HOMING_POSE = (CFG["HOMING_RETROCESO"], CFG["HOMING_RETROCESO_J2"], CFG["HOMING_RETROCESO_J3"])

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
CANASTA = (130.0, 5.0, 36.0)      # soltar atrás (CAD: ángulo 36,6°; zona plegada J2 3-5, J3 >= 30). Antes (130, 44, 98):
                                  # 24,5° entre los eslabones, imposible con el mínimo del CAD
CANASTA_90 = (90.0, 5.0, 36.0)    # segunda canasta, con J1 al frente (no necesita la zona plegada)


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


# ---- las mismas reglas que src/main.cpp (q3MaxTablaArriba, q3MaxFranja, q3MinCamino, excesoFranja, excesoDestino,
# q3MaxCaja, excesoCaja, plegado, excesoMv), con las tablas de config.h
def _interp_tabla(t, q2):
    """Interpolada; fuera de la tabla, el valor del extremo (como el firmware)."""
    return float(np.interp(q2, t[:, 0], t[:, 1]))


def q2_en_zona_soltar(q2):
    return CFG["SOLTAR_Q2_MIN"] <= q2 <= CFG["SOLTAR_Q2_MAX"]


def plegado(q2lo, q2hi, q3lo):
    return q2lo >= CFG["SOLTAR_Q2_MIN"] and q2hi <= CFG["SOLTAR_Q2_MAX"] and q3lo >= CFG["SOLTAR_Q3_MIN"]


def q3_max_franja(q2):
    t = _interp_tabla(CFG["FRANJA_ARRIBA"], q2)
    return max(t, CFG["SOLTAR_Q3_MAX"]) if q2_en_zona_soltar(q2) else t


def q3_min_tabla(q2):
    t = CFG["FRANJA_ABAJO"]
    return -math.inf if q2 < t[0, 0] else _interp_tabla(t, q2)


def exceso_franja(q2, q3, destino=False):
    """<= 0 adentro (camino: Q2_MENOS_Q3_MAX; destino: Q2_MENOS_Q3_DESTINO)."""
    abajo = max(q2 - CFG["Q2_MENOS_Q3_DESTINO" if destino else "Q2_MENOS_Q3_MAX"], q3_min_tabla(q2))
    return max(q3 - q3_max_franja(q2), abajo - q3)


def q3_max_caja(q2):
    t = CFG["CAJA_ARRIBA"]
    return math.inf if q2 < t[0, 0] else _interp_tabla(t, q2)


def exceso_caja(q1, q2, q3):
    return -1000.0 if q1 < CFG["CAJA_J1_MIN"] else q3 - q3_max_caja(q2)


# ---- choques geométricos (vectorizado: todos los J1 de una vez)
def _muestras_plano(q2, q3, paso=5.0):
    p, c, m = plano(q2, q3)
    pts = [np.zeros(2), c, m, p]
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / paso)) + 1)
        out.append(a + np.linspace(0, 1, n)[:, None] * (b - a))
    return np.vstack(out)


def choques_q(q1s, q2, q3, paso=5.0):
    """Choques del brazo (hombro-codo-muñeca-punta) con la tapa, el mástil y el piso, para cada J1 de q1s."""
    rz = _muestras_plano(q2, q3, paso)
    a = np.radians(q1_real(np.atleast_1d(np.asarray(q1s, float))))[:, None]
    x, y, z = -rz[None, :, 0] * np.cos(a), rz[None, :, 0] * np.sin(a), H_HOMBRO + rz[None, :, 1]
    m = MARGEN
    tapa = (((CAJA_Y[0] - m <= y) & (y <= CAJA_Y_ANCHA + m) & (CAJA_X_ANGOSTA[0] - m <= x) & (x <= CAJA_X_ANGOSTA[1] + m)) |
            ((CAJA_Y_ANCHA - m <= y) & (y <= CAJA_Y[1] + m) & (CAJA_X_ANCHA[0] - m <= x) & (x <= CAJA_X_ANCHA[1] + m)))
    mot = set()
    if (tapa & (z < m) & (np.hypot(x, y) > 120)).any():
        mot.add("choca con la caja")
    if (np.hypot(x - MASTIL[0], y - MASTIL[1]) < MASTIL[2] + m).any():
        mot.add("choca con el mástil")
    if (z < -CAJA_ALTO + m).any():
        mot.add("choca con el piso")
    return sorted(mot)


def problemas(q1, q2, q3, choque=True):
    """Motivos por los que (q1, q2, q3) NO sirve como destino de un mv (las reglas de comandoMv + el modelo)."""
    if not all(map(math.isfinite, (q1, q2, q3))):
        return ["ángulos no finitos"]
    m = []
    j1max = Q1_LIM_PLEGADO[1] if plegado(q2, q2, q3) else Q1_LIM[1]
    for n, q, (lo, hi) in (("J1", q1, (Q1_LIM[0], j1max)), ("J2", q2, Q2_LIM), ("J3", q3, Q3_LIM)):
        if not lo - 1e-6 <= q <= hi + 1e-6:
            m.append(f"{n} = {q:.1f}° fuera de [{lo:.0f}, {hi:.1f}]" + (" (más de 108 solo plegado)" if n == "J1" else ""))
    if exceso_franja(q2, q3, destino=True) > -MARGEN_FRANJA:
        m.append(f"franja: con J2 en {q2:.1f}°, J3 hasta {q3_max_franja(q2) - MARGEN_FRANJA:.1f}°")
    if exceso_caja(q1, q2, q3) > -MARGEN_FRANJA:
        m.append(f"caja: con J1 >= {CFG['CAJA_J1_MIN']:.0f} y J2 en {q2:.1f}°, J3 hasta {q3_max_caja(q2) - MARGEN_FRANJA:.1f}°")
    a2, a3 = angulos(q2, q3)
    if not CODO_MIN <= a3 - a2 <= CODO_MAX:
        m.append(f"ángulo entre eslabones {180 + a3 - a2:.1f}° fuera de [{ANG_MIN}, {ANG_MAX}] (CAD)")
    if choque:
        m += choques_q([q1], q2, q3)
    return m


def inversa(x, y, z, tol=0.5):
    """punta (x, y, z) mm -> (q1, q2, q3) del encoder, o (None, motivos). Grilla + Gauss-Newton amortiguado (paso
    limitado a 5° y mínimos cuadrados con amortiguación: no explota si el jacobiano queda casi singular)."""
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
    for _ in range(50):
        f = plano(*q)[0] - obj
        if not np.all(np.isfinite(f)) or np.linalg.norm(f) < 1e-3:
            break
        J = np.column_stack([(plano(q[0] + h[0], q[1] + h[1])[0] - plano(*q)[0]) / 1e-3 for h in ((1e-3, 0), (0, 1e-3))])
        A = np.vstack([J, 0.1 * np.eye(2)])
        paso = np.linalg.lstsq(A, np.r_[-f, 0.0, 0.0], rcond=None)[0]
        n = float(np.linalg.norm(paso))
        if not math.isfinite(n):
            break
        if n > 5.0:
            paso *= 5.0 / n
        q = q + paso
    if not np.all(np.isfinite(q)):
        return None, ["la inversa no convergió"]
    err = float(np.linalg.norm(plano(*q)[0] - obj))
    if err > tol:
        return None, [f"no llega: la punta queda a {err:.0f} mm (fuera del alcance)"]
    return (q1, float(q[0]), float(q[1])), problemas(q1, float(q[0]), float(q[1]))


def punto_previo(s, o):
    """El punto previo de la aproximación de J2/J3, como excesoMv() del firmware (J1 llega en el mismo sentido)."""
    pr = list(o)
    for k in (1, 2):
        if abs(o[k] - s[k]) > TOLPOS[k] and o[k] - CFG["APROX_GRADOS"][k] >= LIM[k][0] + ML:
            pr[k] = o[k] - CFG["APROX_GRADOS"][k]
    return tuple(pr)


def camino_libre(s, o, paso=0.25):
    """Lo que hace comandoMv() del firmware con "mv o" desde s, más los choques del modelo. [] si el ESP32 lo acepta
    EN RECTA (sin punto intermedio: la prueba no los quiere) y el modelo no ve choques; si no, los motivos.
      - destino: límites (J1 hasta 108; hasta 130 solo plegado al salir y al llegar), franja con MARGEN_FRANJA, caja;
      - caja con J1 = máx(salida, llegada) desde la salida (J1 tiene su propia duración: puede llegar antes);
      - J2/J3 en recta hasta el punto previo (APROX_GRADOS abajo) y el último tramo, todo a MARGEN_CAMINO de la franja
        y de la caja (el firmware tolera arrancar más cerca si ya estaba ahí; acá no);
      - choques del brazo para cualquier J1 entre la salida y la llegada (J1 llega en el mismo sentido: no se pasa)."""
    s, o = tuple(map(float, s)), tuple(map(float, o))
    if not all(map(math.isfinite, s + o)):
        return ["ángulos no finitos"]
    m = set(f"destino: {p}" for p in problemas(*o, choque=False))
    if max(o[0], s[0]) > Q1_LIM[1] and (not plegado(o[1], o[1], o[2]) or not plegado(s[1], s[1], s[2])):
        m.add("J1 pasada 108 sin el brazo plegado al salir y al llegar")
    q1c = max(s[0], o[0])
    if exceso_caja(q1c, s[1], s[2]) > -MARGEN_CAMINO:
        m.add("caja: J3 ya alta al salir para la J1 del camino")
    pr = punto_previo(s, o)
    if max(o[0], s[0]) > Q1_LIM[1] and not plegado(pr[1], pr[1], pr[2]):
        # el firmware solo mira la salida y la llegada, pero su freno continuo corta si J2/J3 salen de la zona con J1
        # pasada: el punto previo (2° abajo) también tiene que quedar plegado (la zona es un rectángulo: con salida,
        # previo y llegada adentro, las dos rectas también)
        m.add(f"aproximación: el punto previo (J2 {pr[1]:.1f}, J3 {pr[2]:.1f}) sale de la zona plegada con J1 pasada 108")
    j1s = np.linspace(min(s[0], o[0]), max(s[0], o[0]), max(2, int(math.ceil(abs(o[0] - s[0]) / 2.0)) + 1))
    for a, b in ((s, pr), (pr, o)):
        n = max(2, int(math.ceil(max(abs(b[1] - a[1]), abs(b[2] - a[2])) / paso)) + 1)
        for t in np.linspace(0, 1, n):
            q2, q3 = a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])
            if exceso_franja(q2, q3) > -MARGEN_CAMINO:
                m.add("camino: sale de la franja (el firmware buscaría un punto intermedio)")
            if exceso_caja(q1c, q2, q3) > -MARGEN_CAMINO:
                m.add("camino: pasa sobre la caja con J3 alta")
            a2, a3 = angulos(q2, q3)
            if not CODO_MIN <= a3 - a2 <= CODO_MAX:
                m.add("camino: ángulo entre eslabones fuera del CAD")
        for t in np.linspace(0, 1, max(2, int(math.ceil(n * paso / 2.0)) + 1)):   # choques cada ~2° de J2/J3
            m.update("camino: " + c for c in choques_q(j1s, a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])))
    m.update("salida: " + c for c in choques_q([s[0]], s[1], s[2]))
    m.update("destino: " + c for c in choques_q([o[0]], o[1], o[2]))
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
