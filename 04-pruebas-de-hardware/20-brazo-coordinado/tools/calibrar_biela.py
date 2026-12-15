#!/usr/bin/env python3
"""Recalibra el ángulo del antebrazo del modelo (cinematica.py) después de cambiar la biela del cuatro barras
(30/11: biela marrón de 350 mm entre agujeros; el modelo del 11/11 era con la vieja).

Lleva el brazo a POSES con J1 en 3° (apuntando a la izquierda del robot) y en cada una pide dos medidas con cinta al
centro de la pinza: d = horizontal desde la cara izquierda de la caja (parte angosta, donde está J1) y h = altura
sobre el piso. Guarda resultados/calibracion_biela_<fecha>.csv. Con el brazo (J2), el largo del antebrazo y la pinza
del modelo del 11/11 (no cambian con la biela), ajusta el giro del brazo (constante) y el ángulo del antebrazo (cuadrático en q2, q3) y lo guarda en
resultados/modelo_biela.json, que cinematica.py usa desde entonces.

Uso (en la Pi, con punta.py cerrado; los 12 V prendidos):
    python3 tools/calibrar_biela.py                      # medir (si la WROOM no tiene cero, hace el homing)
    python3 tools/calibrar_biela.py --ajustar CSV        # solo ajustar con un CSV ya medido
"""
import argparse
import json
import math
import sys
import time

import numpy as np

import cinematica as k

POSES = [(20, 8), (30, 25), (40, 15), (40, 40), (50, 25), (50, 55), (60, 30), (60, 60), (65, 35), (70, 60),
         (75, 45), (78, 65)]
H_TAPA = 255.0   # mm, tapa sobre el piso (usuario, 30/11)
B_CARA = 90.0    # mm, eje de J1 -> cara izquierda de la parte angosta


def _ajuste(q2, q3, punta, m, da2):
    """Con el brazo girado da2° respecto del modelo del 11/11: ángulo del antebrazo por mínimos cuadrados y puntas."""
    a2 = np.radians(k._cols(q2, q3, 1) @ m.c2 + da2)
    codo = k.L2 * np.column_stack([np.cos(a2), np.sin(a2)])
    w = punta - m.pinza - codo
    c3 = np.linalg.lstsq(k._cols(q2, q3, 2), np.degrees(np.arctan2(w[:, 1], w[:, 0])), rcond=None)[0]
    a3 = np.radians(k._cols(q2, q3, 2) @ c3)
    return c3, codo + m.L3 * np.column_stack([np.cos(a3), np.sin(a3)]) + m.pinza


def _mejor(q2, q3, punta, m):
    """da2 (de -20 a 20° cada 0,05) que deja menos error, con su c3."""
    mejor = None
    for da2 in np.arange(-20.0, 20.0001, 0.05):
        c3, p = _ajuste(q2, q3, punta, m, da2)
        e = float(np.mean(np.linalg.norm(p - punta, axis=1)))
        if mejor is None or e < mejor[0]:
            mejor = (e, float(da2), c3)
    return mejor[1], mejor[2]


def ajustar(filas, h_tapa, b_cara):
    """filas: (q2, q3, d, h). Ajusta el giro del brazo (da2, constante) y el ángulo del antebrazo (cuadrático), con
    los largos del 11/11 (brazo 350, antebrazo 329, pinza). 30/11: solo el antebrazo no cerraba (59 mm dejando cada
    pose afuera; pedía un antebrazo de 273 mm); con el brazo girado ~11,5°, ~17 mm. Devuelve (da2, c3, media, máx)."""
    m = k.Modelo(k.leer_csv())   # el del 11/11, sin modelo_biela.json
    d = np.asarray(filas, float)
    q2, q3 = d[:, 0], d[:, 1]
    punta = np.column_stack([b_cara + d[:, 2], d[:, 3] - h_tapa - k.H_HOMBRO])   # plano del hombro: afuera, arriba
    da2, c3 = _mejor(q2, q3, punta, m)
    _, p = _ajuste(q2, q3, punta, m, da2)
    errores = []
    for i in range(len(d)):
        r = [j for j in range(len(d)) if j != i]
        dai, _ = _mejor(q2[r], q3[r], punta[r], m)
        ci, _ = _ajuste(q2[r], q3[r], punta[r], m, dai)
        a2 = math.radians((k._cols(q2[i], q3[i], 1) @ m.c2).item() + dai)
        a3 = math.radians((k._cols(q2[i], q3[i], 2) @ ci).item())
        pi = k.L2 * np.array([math.cos(a2), math.sin(a2)]) + m.L3 * np.array([math.cos(a3), math.sin(a3)]) + m.pinza
        errores.append(float(np.linalg.norm(pi - punta[i])))
    print(f"brazo girado {da2:+.2f}° respecto del modelo del 11/11")
    for i in range(len(d)):
        viejo, _, _ = m.plano(q2[i], q3[i])
        print(f"  q2 {q2[i]:5.1f} q3 {q3[i]:5.1f}: medido r {punta[i][0]:4.0f} z {punta[i][1]:5.0f} | modelo viejo "
              f"{np.linalg.norm(viejo - punta[i]):3.0f} mm | nuevo {np.linalg.norm(p[i] - punta[i]):3.0f} mm, "
              f"dejándola afuera {errores[i]:3.0f} mm")
    return da2, c3, float(np.mean(errores)), float(np.max(errores))


def medir(args):
    import punta
    placa = punta.Placa(args.puerto)
    time.sleep(1.0)
    if placa.angulos() is None:
        input("Sin cero: Enter para hacer el homing (\"h\") con el brazo libre... ")
        placa.vaciar()
        placa.mandar("h")
        # esperar el fin ("HOMING,<ms>,..."): pedir "c" o mandar un mv en el medio lo corta ("Homing CORTADO: comando")
        l = placa.esperar(("HOMING,", "HOMING_ERROR"), 180)
        if l is None or not l.startswith("HOMING,") or placa.angulos() is None:
            sys.exit(f"no terminó el homing ({l}): repetir")
    ruta = punta.RES / time.strftime("calibracion_biela_%Y%m%d_%H%M%S.csv")
    filas = []
    with open(ruta, "w") as f:
        f.write(f"# H_tapa {args.h_tapa} mm, B_cara {args.b_cara} mm\nq1,q2,q3,d_mm,h_mm\n")
        for n, (q2, q3) in enumerate(POSES, 1):
            print(f"\n[{n}/{len(POSES)}] J2 {q2}° J3 {q3}°")
            if not punta.ejecutar(placa, [(3.0, float(q2), float(q3))], args.timeout):
                if input("no llegó: Enter salta esta pose, \"c\" corta todo: ").strip() == "c":
                    break
                continue
            s = placa.angulos()
            while True:
                w = input("d h en mm (centro de la pinza; \"s\" salta, \"c\" corta): ").replace(",", " ").split()
                if w[:1] in (["s"], ["c"]):
                    break
                try:
                    dd, hh = float(w[0]), float(w[1])
                    break
                except (ValueError, IndexError):
                    print("Dos números: d h  (por ejemplo: 420 380)")
            if w[:1] == ["c"]:
                break
            if w[:1] == ["s"] or s is None:
                continue
            f.write(f"{s[0]:.2f},{s[1]:.2f},{s[2]:.2f},{dd:.0f},{hh:.0f}\n")
            f.flush()
            filas.append((s[1], s[2], dd, hh))
    punta.ejecutar(placa, [punta.REPOSO], args.timeout)
    print(f"\n[guardado en {ruta}]")
    return filas


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ajustar", metavar="CSV", help="solo ajustar con un CSV ya medido")
    ap.add_argument("--puerto", default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--h-tapa", type=float, default=H_TAPA)
    ap.add_argument("--b-cara", type=float, default=B_CARA)
    args = ap.parse_args()
    if args.ajustar:
        filas = [(r[1], r[2], r[3], r[4]) for r in np.loadtxt(args.ajustar, delimiter=",", comments="#", skiprows=2)]
    else:
        filas = medir(args)
    if len(filas) < 7:
        sys.exit(f"hacen falta al menos 7 poses para ajustar (hay {len(filas)})")
    da2, c3, medio, maximo = ajustar(filas, args.h_tapa, args.b_cara)
    print(f"\nerror de la punta dejando cada pose afuera: {medio:.0f} mm de media, {maximo:.0f} máx (11/11: 10 y 25)")
    if input("¿Guardar el modelo nuevo en resultados/modelo_biela.json? [s/N] ").strip().lower() == "s":
        k.BIELA_JSON.write_text(json.dumps({"da2": da2, "c3": [float(v) for v in c3], "n": len(filas),
                                            "fecha": time.strftime("%Y-%m-%d %H:%M"), "error_mm": round(medio, 1)}))
        print(f"[guardado: {k.BIELA_JSON}; punta.py y el puente lo usan al volver a arrancar]")


if __name__ == "__main__":
    main()
