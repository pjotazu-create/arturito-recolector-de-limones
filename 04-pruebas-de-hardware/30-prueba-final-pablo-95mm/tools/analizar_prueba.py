#!/usr/bin/env python3
"""30 (prueba final de Pablo, balancín de 95 mm): análisis de una corrida de correr_prueba.py (notebook o Pi; no necesita ROS ni el robot).

Qué calcula (ISO 9283 como referencia; posiciones en mm, ángulos en °):
  Ruido de la visión (bloque R): desvío por eje del marcador quieto, imagen por imagen (estéreo y PnP). Es el piso:
      una repetibilidad medida menor que ~3 veces este ruido no se puede distinguir.
  Repetibilidad de pose RP (bloque A): por pose, baricentro de las llegadas, l_j = |x_j - baricentro|,
      RP = l̄ + 3·S_l, con la visión (lo que hace la punta de verdad, con el juego de los engranajes y la correa) y con
      los encoders (FK de los ángulos del LLEGO: lo que cree el robot). La diferencia es lo que los encoders no ven.
      También RP de cada articulación (como repetibilidad.py) y de la orientación del marcador (PnP).
      Si hubo homings en medio, cuánto se corrió el baricentro de cada pose después de cada "h".
      RP del MARCADOR (lo que ve la cámara) y RP de la PUNTA reconstruida (marcador -> punta con la orientación de
      la FK) se informan por separado: si la herramienta gira un poco entre repeticiones, difieren.
  Exactitud de pose AP (bloques A y M): distancia entre el punto pedido y el baricentro medido de la PUNTA
      (marcador -> muñeca -> punta con tools/cinematica95.py). Se separa en
        control  = FK(q del LLEGO) - FK(q objetivo)  (lo que el lazo no llegó)
        inversa  = FK(q objetivo) - pedido           (redondeo a 0,01° y residuo de la inversa)
        modelo   = medido - FK(q del LLEGO)          (cinemática + calibración cámara-brazo + desplazamiento del marcador)
      El desplazamiento del marcador respecto de la muñeca (y una corrección chica de la TF cámara-brazo) se AJUSTAN
      SOLO con el bloque M (>= 8 capturas) y se EVALÚAN con el bloque A; en M, dejando cada punto afuera. Sin M
      suficiente se usa el desplazamiento previo y la exactitud "ajustada" queda como no disponible. La traslación
      vertical de la TF y la altura del marcador NO se distinguen con estos datos (el eje z de la herramienta es
      siempre vertical): se fija d_z = 0 y off_z absorbe las dos.
  Alcance (bloque M): qué puntos del mapa llegó y dónde quedó la punta (radio y altura medidos).
  Control (todos los mv): duración, |error| del LLEGO por articulación, sobrepaso subiendo, cortes y reintentos.
  Trayectoria (bloque T): por camino y sentido, la punta medida durante el movimiento, re-muestreada por avance a lo
      largo del camino (longitud de arco de la FK de los encoders): RT_arco = máx(l̄ + 3·S_l) entre repeticiones. NO
      es la RT de ISO 9283 (planos normales a la trayectoria comandada): es una métrica propia comparable entre
      corridas. Estéreo y PnP se calculan por separado (nunca mezclados en un recorrido); un recorrido con huecos sin
      imágenes se descarta, y con menos de --min-rep repeticiones válidas el resultado se marca INSUFICIENTE.

Uso:
    python3 tools/analizar_prueba.py ~/pruebas_30/20261215_103000
    python3 tools/analizar_prueba.py <dir> --calib <dir con left/right.yaml>
Escribe en <dir>/analisis/: informe.txt, resumen.json, correccion.json, pares_q_marcador.csv y fig_*.png.
"""
import argparse
import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

AQUI = Path(__file__).absolute().parent
LADO_MM = 33.6
TOL_PAR = 0.02      # s: dos imágenes izq/der son un par estéreo si sus stamps difieren menos que esto
OFF_PREVIO = np.array([53.7, -110.3, 44.8])   # mm, ajuste del 2/12 (media de pnp_left, pnp_right y estéreo)
CIN = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])   # brazo_base -> marco de cinematica95.py: (x, y, z) -> (-y, x, z)
OBJ = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], float) * LADO_MM / 2

INFORME = []


def say(*a):
    t = " ".join(str(x) for x in a)
    print(t)
    INFORME.append(t)


def rp(xs):
    """ISO 9283: xs (n x d) -> (baricentro, RP = l̄ + 3·S_l, l̄, S_l)."""
    xs = np.atleast_2d(np.asarray(xs, float))
    if xs.shape[0] == 1 and xs.shape[1] > 3:
        xs = xs.T
    m = xs.mean(0)
    l = np.linalg.norm(xs - m, axis=1)
    s = l.std(ddof=1) if len(l) > 1 else 0.0
    return m, l.mean() + 3 * s, l.mean(), s


def leer_csv(ruta):
    if not ruta.exists():
        return []
    with open(ruta) as f:
        return list(csv.DictReader(f))


def num(v, d=np.nan):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


# ------------------------------------------------------------------ calibración de las cámaras
def cargar_calib(d, calib_dir):
    import yaml
    cal = {}
    for base in [Path(calib_dir).expanduser()] if calib_dir else [d]:
        for s in ("left", "right"):
            f = base / f"{s}.yaml"
            if f.exists() and f.stat().st_size > 0:
                y = yaml.safe_load(f.read_text())
                cal[s] = {"K": np.array(y["camera_matrix"]["data"]).reshape(3, 3),
                          "D": np.array(y["distortion_coefficients"]["data"]),
                          "R": np.array(y["rectification_matrix"]["data"]).reshape(3, 3),
                          "P": np.array(y["projection_matrix"]["data"]).reshape(3, 4)}
    if len(cal) < 2:
        info = json.loads((d / "meta.json").read_text()).get("camera_info", {})
        for s, i in info.items():
            if s not in cal and i.get("P") and any(i["P"]):
                cal[s] = {"K": np.array(i["K"]).reshape(3, 3), "D": np.array(i["D"]), "R": np.array(i["R"]).reshape(3, 3),
                          "P": np.array(i["P"]).reshape(3, 4)}
    if "left" not in cal:
        raise SystemExit("sin calibración de la cámara izquierda: --calib <carpeta con left.yaml y right.yaml>")
    return cal


class Vision:
    def __init__(self, cal):
        import cv2
        self.cv2, self.cal = cv2, cal
        self.KR = {s: c["P"][:, :3] for s, c in cal.items()}      # intrínseca RECTIFICADA de cada cámara
        for s, K in self.KR.items():
            if not (np.all(np.isfinite(K)) and K[0, 0] > 0 and K[1, 1] > 0):
                raise SystemExit(f"calibración {s}: focal inválida {K[0, 0]}, {K[1, 1]}")
        self.f = self.KR["left"][0, 0]
        self.B = None
        if "right" in cal:
            b = -cal["right"]["P"][0, 3] / cal["right"]["P"][0, 0] * 1000   # mm
            self.B = float(b) if math.isfinite(b) and abs(b) > 1e-6 else None
        self.lado_ref, self.max_dy, self.max_lado = LADO_MM, 2.0, 0.15   # mm, px, fracción

    def rect(self, lado, px):
        c = self.cal[lado]
        return self.cv2.undistortPoints(np.asarray(px, float).reshape(-1, 1, 2), c["K"], c["D"], R=c["R"],
                                        P=c["P"]).reshape(-1, 2)

    def pnp(self, lado, r):
        """esquinas rectificadas (4 x 2) -> centro (mm, marco rectificado izquierdo), matriz de rotación."""
        if lado == "right" and self.B is None:
            return None, None          # sin baseline no se puede pasar al marco izquierdo
        ok, rv, tv = self.cv2.solvePnP(OBJ, r.astype(np.float64), self.KR[lado], None, flags=self.cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or not np.all(np.isfinite(tv)):
            return None, None
        pc = tv.ravel() + (np.array([self.B, 0, 0]) if lado == "right" else 0)
        return pc, self.cv2.Rodrigues(rv)[0]

    def estereo(self, rl, rr):
        """esquinas rectificadas izq/der -> centro (mm) y lado medido (mm)."""
        Pl, Pr = self.cal["left"]["P"], self.cal["right"]["P"]
        disp = (rl[:, 0] - Pl[0, 2]) - (rr[:, 0] - Pr[0, 2])
        if np.any(disp <= 0.5):
            return None, None
        z = self.f * self.B / disp
        X = (rl[:, 0] - Pl[0, 2]) * z / Pl[0, 0]
        Y = (rl[:, 1] - Pl[1, 2]) * z / Pl[1, 1]
        pts = np.column_stack([X, Y, z])
        lado = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
        # controles: misma fila en las dos imágenes rectificadas y lado del marcador razonable
        if np.max(np.abs(rl[:, 1] - rr[:, 1])) > self.max_dy or abs(lado / self.lado_ref - 1) > self.max_lado:
            return None, lado
        return pts.mean(0), lado


def emparejar(izq, der, tol=TOL_PAR):
    """Pares estéreo 1 a 1 por stamp: izq/der = [(stamp, ...)]. Devuelve [(i, j, dt)] sin repetir imágenes."""
    cand = sorted((abs(a[0] - b[0]), i, j) for i, a in enumerate(izq) for j, b in enumerate(der) if abs(a[0] - b[0]) < tol)
    usados_i, usados_j, pares = set(), set(), []
    for dt, i, j in cand:
        if i not in usados_i and j not in usados_j:
            usados_i.add(i)
            usados_j.add(j)
            pares.append((i, j, dt))
    return sorted(pares)


# ------------------------------------------------------------------ cinemática de 95 mm
def cargar_95(calib_brazo=None):
    """Cinemática de 95 mm (tools/cinematica95.py) y la TF cámara -> brazo_base (calib_camara_brazo.json)."""
    sys.path.insert(0, str(AQUI))
    import cinematica95 as k
    c = json.loads(Path(calib_brazo or AQUI / "calib_camara_brazo.json").expanduser().read_text())
    return k, np.array(c["R"], float), np.array(c["t_mm"], float), AQUI


class Brazo:
    def __init__(self, k, R, t, pinza):
        self.k, self.R, self.t = k, R, t
        self.pinza = np.array([pinza[0], 0.0, pinza[1]])

    def a_brazo(self, pc):
        """cámara rectificada izquierda (mm) -> marco de cinematica95.py (mm)."""
        return CIN @ (self.R @ pc + self.t)

    def rot_a_brazo(self, Rm):
        return CIN @ self.R @ Rm

    def fk(self, q):
        tip, pts = self.k.directa(*q)
        tip, base, mun = np.array(tip), np.array(pts[0]), np.array(pts[2])
        u = tip[:2] - base[:2]
        n = np.linalg.norm(u)
        if n < 1e-6:
            raise ValueError("punta sobre el eje de J1: orientación indefinida")
        u = np.r_[u / n, 0]
        v = np.cross([0, 0, 1], u)
        return tip, mun, np.column_stack([u, v, [0, 0, 1]])


def rodrigues(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    Kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * Kx + (1 - math.cos(th)) * Kx @ Kx


def ajustar(datos, con_tf=True, prior=(30.0, math.radians(3), 30.0), sigma=2.0):
    """datos: lista de (m: marcador medido en el marco del brazo, W: muñeca FK, M: marco de la herramienta).
    Ajusta off (marcador respecto de la muñeca) y, con con_tf, una corrección rígida chica (giro w, traslación d) de la
    TF cámara-brazo:  R(w)·m + d = W + M·off  (Gauss-Newton). Priors suaves (off cerca del 2/12 ± 30 mm, w 0 ± 3°,
    d 0 ± 30 mm) para que no se dispare con pocos puntos o con J1 en un rango chico. sigma: ruido supuesto de cada
    medición (mm) para pesar residuos contra priors.
    d_z NO se ajusta: con el eje z de la herramienta siempre vertical, d_z y off_z entran como d_z - off_z (el
    jacobiano tiene rango 8 de 9; revisión del 15/12). Queda d_z = 0 y off_z absorbe la diferencia."""
    s_off, s_w, s_d = prior
    x = np.r_[np.zeros(6), OFF_PREVIO]
    x_prior = x.copy()
    sig = np.r_[[s_w] * 3, [s_d] * 3, [s_off] * 3]
    cols = [0, 1, 2, 3, 4, 6, 7, 8] if con_tf else [6, 7, 8]
    for _ in range(6 if con_tf else 1):
        Rw = rodrigues(x[:3])
        A, b = [], []
        for m, W, M in datos:
            mr = Rw @ m
            r = mr + x[3:6] - W - M @ x[6:]
            J = np.hstack([-np.array([[0, -mr[2], mr[1]], [mr[2], 0, -mr[0]], [-mr[1], mr[0], 0]]), np.eye(3), -M])
            A.append(J[:, cols] / sigma)
            b.append(-r / sigma)
        P = np.diag(1 / sig[cols])
        A = np.vstack(A + [P])
        b = np.concatenate(b + [-P @ (x[cols] - x_prior[cols])])
        inc = np.linalg.lstsq(A, b, rcond=None)[0]
        x[cols] += inc
        if np.linalg.norm(inc) < 1e-6:
            break
    return {"w": x[:3].copy(), "d": x[3:6].copy(), "off": x[6:].copy()}


def aplicar(corr, m):
    return rodrigues(corr["w"]) @ m + corr["d"]


# ------------------------------------------------------------------ análisis
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dir")
    ap.add_argument("--calib-brazo", help="json con R y t_mm de la cámara al brazo (def. tools/calib_camara_brazo.json)")
    ap.add_argument("--calib", help="carpeta con left.yaml y right.yaml (si no, las de la corrida o el camera_info)")
    ap.add_argument("--lado", type=float, default=LADO_MM, help="lado negro del ArUco en mm (def. 33,6: medirlo)")
    ap.add_argument("--latencia", type=float, default=0.0, help="s que se restan al tiempo de cada imagen (def. 0)")
    ap.add_argument("--tol-par", type=float, default=TOL_PAR, help="s entre stamps izq/der para un par estéreo (def. 0,02)")
    ap.add_argument("--hueco-max", type=float, default=0.15,
                    help="fracción máxima del camino sin imágenes en un recorrido del bloque T (def. 0,15)")
    ap.add_argument("--sigma", type=float, default=2.0, help="ruido supuesto de cada captura para el ajuste, mm (def. 2)")
    ap.add_argument("--min-rep", type=int, default=None,
                    help="repeticiones válidas mínimas para dar una RT_arco (def. todas las del plan)")
    ap.add_argument("--sin-figuras", action="store_true")
    args = ap.parse_args()
    global OBJ
    OBJ = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], float) * args.lado / 2

    d = Path(args.dir).expanduser()
    out = d / "analisis"
    out.mkdir(exist_ok=True)
    plan = json.loads((d / "plan.json").read_text())
    poses = plan["poses"]
    k, Rtf, ttf, d20 = cargar_95(args.calib_brazo)
    br = Brazo(k, Rtf, ttf, plan["meta"]["pinza_mm"])
    vis = Vision(cargar_calib(d, args.calib))
    vis.lado_ref = args.lado
    campos_px = [f"c{j}{e}" for j in range(4) for e in "xy"]
    det_crudo = leer_csv(d / "detecciones.csv")
    det = [r for r in det_crudo if r.get("lado") in ("left", "right") and r.get("fase") and str(r.get("paso", "")).isdigit()
           and all(math.isfinite(num(r.get(c))) for c in campos_px + ["t"])]
    for r in det:   # tiempo de cada imagen: su stamp si está en el mismo reloj que la Pi; si no, la recepción
        st, tr = num(r.get("stamp")), num(r["t"])
        r["_ts"] = (st if math.isfinite(st) and abs(st - tr) < 1.0 else tr) - args.latencia
    lleg = [r for r in leer_csv(d / "llegadas.csv") if str(r.get("paso", "")).isdigit()
            and all(math.isfinite(num(r.get(c))) for c in ("q1", "q2", "q3", "obj1", "obj2", "obj3", "t_cmd", "t_llego"))]
    est = np.array([[num(r.get(c)) for c in ("t", "q1", "q2", "q3")] for r in leer_csv(d / "estado.csv")]).reshape(-1, 4)
    est = est[np.all(np.isfinite(est), axis=1)]
    if len(est):
        est = est[np.unique(est[:, 0], return_index=True)[1]]       # ordenado por tiempo y sin repetidos (np.interp)
    eventos = leer_csv(d / "eventos.csv")
    res = {"dir": str(d), "tools": str(d20), "baseline_mm": vis.B}
    descartadas = len(det_crudo) - len(det)
    say(f"=== Prueba 30 (95 mm) en {d.name}: {len(lleg)} LLEGO, {len(det)} detecciones"
        + (f" ({descartadas} filas incompletas descartadas)" if descartadas else "") + f", {len(est)} estados; baseline "
        + (f"{vis.B:.1f} mm" if vis.B is not None else "NO DISPONIBLE (sin estéreo ni PnP derecho)"))

    # LLEGO del último mv de cada paso
    ult = {}
    for r in lleg:
        ult[int(r["paso"])] = r

    # ---- capturas quieto / ruido: agrupar por paso
    caps = defaultdict(lambda: {"left": [], "right": []})
    meta_paso = {}
    for r in det:
        if r["fase"] not in ("quieto", "ruido"):
            continue
        i = int(r["paso"])
        px = np.array([num(r[f"c{j}{e}"]) for j in range(4) for e in "xy"]).reshape(4, 2)
        caps[i][r["lado"]].append((r["_ts"], px))
        meta_paso[i] = r

    def medir_captura(c):
        """Estimaciones de una captura: con las esquinas promediadas, y por imagen (para el ruido)."""
        o, por_img = {}, defaultdict(list)
        rect = {s: [(t, vis.rect(s, px)) for t, px in c[s]] for s in ("left", "right")}
        for s in ("left", "right"):
            if rect[s]:
                pc, Rm = vis.pnp(s, np.mean([r for _, r in rect[s]], 0))
                if pc is not None:
                    o["pnp_" + s] = pc
                    o["rot_" + s] = Rm
                for _, r in rect[s]:
                    pc1, _ = vis.pnp(s, r)
                    if pc1 is not None:
                        por_img["pnp_" + s].append(pc1)
        if vis.B and rect["left"] and rect["right"]:
            idx = emparejar(rect["left"], rect["right"], args.tol_par)
            pares = [(rect["left"][i][1], rect["right"][j][1]) for i, j, _ in idx]
            dts.extend(dt for _, _, dt in idx)
            if len(pares) >= 2:
                pc, lado = vis.estereo(np.mean([a for a, _ in pares], 0), np.mean([b for _, b in pares], 0))
                if pc is not None:
                    o["estereo"], o["lado_estereo"] = pc, lado
                for a, b in pares:
                    pc1, _ = vis.estereo(a, b)
                    if pc1 is not None:
                        por_img["estereo"].append(pc1)
        return o, por_img

    dts = []
    capt = {}
    for i, c in sorted(caps.items()):
        o, pi = medir_captura(c)
        capt[i] = {"est": o, "img": pi, "meta": meta_paso[i], "n": {s: len(c[s]) for s in c}}

    if dts:
        say(f"   pares estéreo por stamp: {len(dts)}, |dt| medio {1000 * np.mean(dts):.1f} ms, máx {1000 * max(dts):.1f} ms "
            f"(tolerancia {1000 * args.tol_par:.0f} ms)")
    # ---- R: ruido de la visión
    say("\n== Ruido de la visión (bloque R, brazo quieto): desvío por imagen en el marco de la cámara (mm)")
    ruido = {}
    for i, c in capt.items():
        if c["meta"]["fase"] != "ruido":
            continue
        for met, xs in c["img"].items():
            if len(xs) >= 5:
                xs = np.array(xs)
                _, r_, _, _ = rp(xs)
                sd = xs.std(0, ddof=1)
                ruido.setdefault(met, []).append({"paso": i, "n": len(xs), "sd_xyz": sd.round(2).tolist(), "rp": round(r_, 2)})
                say(f"   paso {i} {met:10s} n {len(xs):3d}  σ x {sd[0]:.2f} y {sd[1]:.2f} z(prof.) {sd[2]:.2f}  "
                    f"'RP' de la visión sola {r_:.2f} mm  (con 10 imágenes promediadas ≈ {r_ / math.sqrt(10):.2f})")
    if len([1 for c in capt.values() if c["meta"]["fase"] == "ruido"]) >= 2:
        rr = [c for c in capt.values() if c["meta"]["fase"] == "ruido"]
        for met in ("estereo", "pnp_left", "pnp_right"):
            if all(met in c["est"] for c in rr):
                say(f"   deriva {met} entre la primera y la última captura de ruido: "
                    f"{np.linalg.norm(rr[-1]['est'][met] - rr[0]['est'][met]):.2f} mm")
    lados = [c["est"]["lado_estereo"] for c in capt.values() if "lado_estereo" in c["est"]]
    if lados:
        say(f"   lado del marcador medido por estéreo {np.mean(lados):.2f} ± {np.std(lados):.2f} mm (impreso {args.lado}): "
            f"escala {np.mean(lados) / args.lado:.3f}")
    res["ruido"] = ruido

    # ---- marcador en el marco del brazo y FK de cada captura
    filas = []   # una por captura quieto con LLEGO
    for i, c in capt.items():
        if c["meta"]["fase"] != "quieto" or i not in ult:
            continue
        L = ult[i]
        q = [num(L[f"q{j}"]) for j in (1, 2, 3)]
        tip, mun, M = br.fk(q)
        bloque = L["bloque"]
        pose = L["pose"]
        f = {"paso": i, "bloque": bloque, "ciclo": L["ciclo"], "pose": pose, "calent": L["calentamiento"] == "True",
             "q": q, "obj_q": [num(L[f"obj{j}"]) for j in (1, 2, 3)], "tip_fk": tip, "mun": mun, "M": M,
             "pedido": np.array(poses[pose]["xyz"]) if pose in poses else None, "est": c["est"]}
        f["met"] = next((m for m in ("estereo", "pnp_left", "pnp_right") if m in c["est"]), None)
        filas.append(f)
    if not filas:
        say("\n¡Ninguna captura quieta con el marcador! (¿se ve el ID? mirar fotos/). Sigo con control y trayectorias.")

    def m_brazo(f, met=None):
        met = met or f["met"]
        return br.a_brazo(f["est"][met]) if met in f["est"] else None

    # ---- desplazamiento del marcador y corrección de la TF
    say("\n== Desplazamiento del marcador respecto de la muñeca (marco de la herramienta: a lo largo de los dedos, "
        "izquierda, arriba; mm)")
    say(f"   previo (2/12): {OFF_PREVIO.round(1).tolist()}   medido a mano (2/12): derecha 89, arriba 19 -> [?, -89, 19]")
    fM = [f for f in filas if f["bloque"] == "M" and f["met"]]
    fA = [f for f in filas if f["bloque"] == "A" and f["met"] and not f["calent"]]
    fH = [f for f in filas if f["bloque"] == "H" and f["met"]]
    corr0 = {"w": np.zeros(3), "d": np.zeros(3), "off": OFF_PREVIO.copy()}
    corr1 = corr2 = None
    # el ajuste usa SOLO el bloque M (calibrar y evaluar con A daría una exactitud optimista) y, si alcanza, solo las
    # capturas estéreo (PnP de una cámara tiene ~5 veces más ruido en profundidad: no mezclar)
    fM_est = [f for f in fM if f["met"] == "estereo"]
    fM_fit = fM_est if len(fM_est) >= 8 else fM
    if len(fM) >= 8:
        datos = [(m_brazo(f), f["mun"], f["M"]) for f in fM_fit]
        corr1 = ajustar(datos, con_tf=False, sigma=args.sigma)
        corr2 = ajustar(datos, con_tf=True, sigma=args.sigma)
        say(f"   ajustado con el bloque M, {len(fM_fit)} capturas " + ("estéreo" if fM_fit is fM_est else
            "(mezcla estéreo/PnP: pocas estéreo)") + f" (sigma {args.sigma:g} mm)")
        say(f"   solo el desplazamiento: {corr1['off'].round(1).tolist()}")
        say(f"   desplazamiento + corrección de la TF: off {corr2['off'].round(1).tolist()} (off_z incluye el error "
            f"vertical de la TF), giro {np.degrees(corr2['w']).round(2).tolist()}°, traslación "
            f"{corr2['d'].round(1).tolist()} mm (d_z fija en 0)")
    else:
        say(f"   bloque M con {len(fM)} capturas (< 8): NO se ajusta; se usa el previo y la exactitud ajustada queda "
            "NO DISPONIBLE")
    (out / "correccion.json").write_text(json.dumps(
        {k_: {kk: np.asarray(vv).tolist() for kk, vv in c_.items()} for k_, c_ in
         (("previo", corr0), ("off", corr1), ("off_tf", corr2)) if c_}, indent=1))
    correcciones = [("previo 2/12", corr0)] + ([("off ajustado", corr1), ("off + TF", corr2)] if corr2 else [])
    cbest = corr2 or corr0

    def punta_medida(f, corr, met=None):
        m = m_brazo(f, met)
        if m is None:
            return None
        return aplicar(corr, m) + f["M"] @ (br.pinza - corr["off"])

    # ---- A: repetibilidad y exactitud de pose
    res["A"] = {}
    if fA:
        say(f"\n== Bloque A: repetibilidad y exactitud de pose ({len(set(f['ciclo'] for f in fA))} ciclos medidos)")
        say("   RP marcador = lo que ve la cámara; RP punta = la punta reconstruida (marcador -> punta con la orientación"
            " de la FK); RP enc. = FK de los encoders (lo que cree el robot); mm. AP ajustada solo si hubo bloque M")
        for pose in ("P1", "P2", "P3", "P4", "P5"):
            fp = [f for f in fA if f["pose"] == pose]
            if len(fp) < 2:
                continue
            mets = [m for m in ("estereo", "pnp_left", "pnp_right") if all(m in f["est"] for f in fp)]
            met = mets[0] if mets else None
            o = {"n": len(fp), "met": met}
            if met:
                xs = np.array([f["est"][met] for f in fp])
                bar, rpv, lm, sl = rp(xs)
                xa = np.array([br.a_brazo(x) for x in xs])
                # RP del MARCADOR (lo que ve la cámara) y de la PUNTA reconstruida (marcador -> punta con la FK)
                pts = np.array([punta_medida(f, cbest, met) for f in fp])
                o.update(rp_vision=rpv, rp_marcador=rpv, rp_punta=rp(pts)[1], sd_brazo=xa.std(0, ddof=1).tolist(),
                         l_med=lm, s_l=sl)
                for m2 in mets[1:]:
                    o[f"rp_{m2}"] = rp(np.array([f["est"][m2] for f in fp]))[1]
            tf = np.array([f["tip_fk"] for f in fp])
            o["rp_encoders"] = rp(tf)[1]
            qs = np.array([f["q"] for f in fp])
            o["rp_q"] = [rp(qs[:, j:j + 1])[1] for j in range(3)]
            o["err_q"] = (qs.mean(0) - np.array(fp[0]["obj_q"])).tolist()
            ped = fp[0]["pedido"]
            fk_obj = br.fk(fp[0]["obj_q"])[0]
            o["control_mm"] = float(np.linalg.norm(tf.mean(0) - fk_obj))     # FK(q medido) - FK(q objetivo)
            o["inversa_mm"] = float(np.linalg.norm(fk_obj - ped))            # FK(q objetivo) - pedido
            for nom, corr in correcciones:
                if met:
                    pm = np.array([punta_medida(f, corr) for f in fp]).mean(0)
                    o[f"AP {nom}"] = float(np.linalg.norm(pm - ped))
                    o[f"APxyz {nom}"] = (pm - ped).tolist()
            # orientación (PnP de la cámara con más detecciones)
            lado = "left" if all("rot_left" in f["est"] for f in fp) else ("right" if all("rot_right" in f["est"] for f in fp) else None)
            if lado:
                Rs = [br.rot_a_brazo(f["est"]["rot_" + lado]) for f in fp]
                U, _, Vt = np.linalg.svd(sum(Rs))
                Rm = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt     # rotación media con det = +1
                import cv2
                ang = np.array([np.degrees(cv2.Rodrigues(Rm.T @ Ri)[0].ravel()) for Ri in Rs])
                # ±3·S de cada componente alrededor de la media (como la repetibilidad angular de ISO 9283)
                o["rp_orient"] = (3 * ang.std(0, ddof=1)).tolist()
                n = Rm[:, 2]
                o["normal_elev"] = math.degrees(math.asin(max(-1, min(1, n[2]))))
            res["A"][pose] = o
            say(f"   {pose} q {[round(v, 1) for v in fp[0]['obj_q']]}  n {len(fp)}  RP marcador "
                f"{o.get('rp_marcador', float('nan')):.2f} / punta {o.get('rp_punta', float('nan')):.2f} ({met})  "
                f"RP enc. {o['rp_encoders']:.2f}  RP J1/J2/J3 {'/'.join(f'{v:.3f}' for v in o['rp_q'])}°")
            if met:
                say("        AP " + "  ".join(f"{nom}: {o[f'AP {nom}']:.1f}" for nom, _ in correcciones) +
                    f"   (control {o['control_mm']:.2f}, inversa {o['inversa_mm']:.2f})" + (f"   orient. ±3S "
                                                            f"{np.round(o['rp_orient'], 2).tolist()}°, normal "
                                                            f"{o['normal_elev']:+.1f}° de la horizontal" if lado else ""))
        if res["A"]:
            peor = max(res["A"].values(), key=lambda o: o.get("rp_vision", 0))
            say(f"   PEOR RP visión {peor.get('rp_vision', float('nan')):.2f} mm; peor RP encoders "
                f"{max(o['rp_encoders'] for o in res['A'].values()):.2f} mm; peor RP J1/J2/J3 " +
                "/".join(f"{max(o['rp_q'][j] for o in res['A'].values()):.3f}" for j in range(3)) + "°")
        # efecto de los homings
        pasos_h = [i for i, s in enumerate(plan["pasos"]) if s["tipo"] == "cmd" and s["cmd"] == "h" and s.get("bloque") == "A"]
        if pasos_h:
            say(f"   homings en el bloque A antes de los pasos {pasos_h}: corrimiento del baricentro (visión, mm) por época")
            for pose in res["A"]:
                fp = [f for f in fA if f["pose"] == pose and res["A"][pose]["met"]]
                grupos = defaultdict(list)
                for f in fp:
                    grupos[sum(1 for h in pasos_h if h < f["paso"])].append(f["est"][res["A"][pose]["met"]])
                bars = [np.mean(v, 0) for _, v in sorted(grupos.items()) if v]
                if len(bars) > 1:
                    saltos = [np.linalg.norm(b - bars[0]) for b in bars[1:]]
                    say(f"     {pose}: " + "  ".join(f"{s:.2f}" for s in saltos))

    # ---- H: repetibilidad después de cada homing (P1 con "h" antes de cada visita)
    if len(fH) >= 2:
        met = next((m for m in ("estereo", "pnp_left", "pnp_right") if all(m in f["est"] for f in fH)), None)
        o = {"n": len(fH), "met": met, "rp_encoders": rp(np.array([f["tip_fk"] for f in fH]))[1]}
        if met:
            o["rp_marcador"] = rp(np.array([f["est"][met] for f in fH]))[1]
            o["rp_punta"] = rp(np.array([punta_medida(f, cbest, met) for f in fH]))[1]
        res["H"] = o
        say(f"\n== Bloque H: P1 después de {len(fH)} homings: RP marcador {o.get('rp_marcador', float('nan')):.2f} / punta "
            f"{o.get('rp_punta', float('nan')):.2f} mm ({met}); RP encoders {o['rp_encoders']:.2f} mm. Comparar con la RP "
            "de P1 del bloque A corrido con --homing-cada 0: la diferencia es lo que agrega el homing")

    # ---- M: exactitud en el volumen y alcance
    res["M"] = []
    if fM:
        say(f"\n== Bloque M: exactitud y alcance ({len(fM)} puntos con el marcador; error = medido - pedido, mm)")
        say("   con off + TF ajustados SIN ese punto (dejando uno afuera)" if corr2 else
            "   con el desplazamiento PREVIO (M no alcanzó para ajustar)")
        errs = []
        for j, f in enumerate(fM):
            resto = [(m_brazo(g), g["mun"], g["M"]) for g in fM_fit if g is not f]
            c = ajustar(resto, con_tf=True, sigma=args.sigma) if corr2 else corr0
            pm = punta_medida(f, c)
            e = pm - f["pedido"]
            ec = f["tip_fk"] - br.fk(f["obj_q"])[0]          # control: FK(q medido) - FK(q objetivo)
            em = pm - f["tip_fk"]
            r_med = math.hypot(pm[0], pm[1])
            errs.append(e)
            res["M"].append({"pose": f["pose"], "pedido": f["pedido"].tolist(), "medido": pm.tolist(), "err": e.tolist(),
                             "control": ec.tolist(), "modelo": em.tolist(), "r_medido": r_med, "q": f["q"], "met": f["met"]})
            say(f"   {f['pose']} pedido {np.round(f['pedido']).astype(int).tolist()} r {math.hypot(*f['pedido'][:2]):.0f}  "
                f"medido r {r_med:.0f} z {pm[2]:.0f}  |err| {np.linalg.norm(e):5.1f}  (control {np.linalg.norm(ec):.1f}, "
                f"modelo {np.linalg.norm(em):.1f}) [{f['met']}]")
        E = np.array(errs)
        say(f"   |err| media {np.linalg.norm(E, axis=1).mean():.1f}, máx {np.linalg.norm(E, axis=1).max():.1f}; "
            f"RMS por eje x {np.sqrt((E[:, 0] ** 2).mean()):.1f} y {np.sqrt((E[:, 1] ** 2).mean()):.1f} "
            f"z {np.sqrt((E[:, 2] ** 2).mean()):.1f}")
        rs = [o["r_medido"] for o in res["M"]]
        say(f"   alcance: la punta llegó hasta r = {max(rs):.0f} mm medido "
            f"({max(math.hypot(*o['pedido'][:2]) for o in res['M']):.0f} pedido)")
    pedidos_M = [n for n, p in poses.items() if p["bloque"] == "M"]
    llegados = {r["pose"] for r in lleg if r["bloque"] == "M" and r["captura"] == "quieto"}
    faltan = [n for n in pedidos_M if n not in llegados]
    sin_ver = [n for n in pedidos_M if n in llegados and n not in {f['pose'] for f in fM}]
    if pedidos_M:
        say(f"   puntos del mapa: {len(pedidos_M)} planeados, {len(llegados)} con LLEGO, {len(fM)} con el marcador visto"
            + (f"; sin llegar: {faltan}" if faltan else "") + (f"; sin ver el marcador: {sin_ver}" if sin_ver else ""))

    # pares para recalibrar la cinemática (cinematica95.py: C2, K3, L3, PINZA)
    with open(out / "pares_q_marcador.csv", "w", newline="") as fcsv:
        w = csv.writer(fcsv)
        w.writerow(["paso", "bloque", "pose", "q1", "q2", "q3", "met", "mx", "my", "mz", "punta_x", "punta_y", "punta_z"])
        for f in filas:
            if f["met"]:
                m = aplicar(cbest, m_brazo(f))
                pm = punta_medida(f, cbest)
                w.writerow([f["paso"], f["bloque"], f["pose"], *f["q"], f["met"], *np.round(m, 2), *np.round(pm, 2)])

    # ---- control
    say("\n== Control (todos los mv con LLEGO)")
    res["control"] = {}
    if lleg:
        dur = np.array([num(r["dur_s"]) for r in lleg])
        e = np.abs(np.array([[num(r[f"e{j}"]) for j in (1, 2, 3)] for r in lleg]))
        reint = sum(1 for r in lleg if int(num(r["intentos"], 1)) > 1)
        cortes = [r["texto"] for r in eventos if r["tipo"] == "resp" and r["texto"].startswith(("MV_ERROR", "HOMING_ERROR"))]
        # sobrepaso subiendo (bajando el firmware se pasa 2° a propósito y vuelve subiendo)
        sob = [[], [], []]
        if len(est):
            for r in lleg:
                t0, t1 = num(r["t_cmd"]), num(r["t_llego"])
                ven = (est[:, 0] >= t0) & (est[:, 0] <= t1)
                if ven.sum() < 3:
                    continue
                q0 = est[np.searchsorted(est[:, 0], t0) - 1 if np.searchsorted(est[:, 0], t0) > 0 else 0, 1:]
                for j in range(3):
                    obj = num(r[f"obj{j + 1}"])
                    if obj - q0[j] > 1.0:
                        sob[j].append(max(0.0, est[ven, j + 1].max() - obj))
        res["control"] = {"n": len(lleg), "dur_med": float(np.median(dur)), "dur_p95": float(np.percentile(dur, 95)),
                          "e_max": e.max(0).tolist(), "e_med": e.mean(0).tolist(), "reintentos": reint, "cortes": cortes,
                          "sobrepaso_max": [max(s) if s else None for s in sob]}
        say(f"   {len(lleg)} mv; duración mediana {np.median(dur):.1f} s (p95 {np.percentile(dur, 95):.1f}); |e LLEGO| "
            f"medio J1/J2/J3 {'/'.join(f'{v:.3f}' for v in e.mean(0))}°, máx {'/'.join(f'{v:.3f}' for v in e.max(0))}°")
        say("   sobrepaso subiendo (máx) J1/J2/J3: " + "/".join("-" if not s else f"{max(s):.2f}" for s in sob) +
            f"°; reintentos {reint}; cortes {len(cortes)}" + (f": {cortes[:3]}" if cortes else ""))

    # ---- T: trayectorias
    res["T"] = {}
    movs = [r for r in det if r["fase"] == "mov"]
    if movs and len(est):
        say("\n== Bloque T: trayectorias (punta medida durante el movimiento; mm)")
        min_rep = args.min_rep or int(plan["meta"].get("tray_rep", 10))
        por = defaultdict(lambda: {"left": [], "right": []})
        for r in movs:
            px = np.array([num(r[f"c{j}{e}"]) for j in range(4) for e in "xy"]).reshape(4, 2)
            por[(r["tray"], r["sentido"], int(r["rep"]), int(r["paso"]))][r["lado"]].append((r["_ts"], px))
        qi = lambda t: np.array([np.interp(t, est[:, 0], est[:, j]) for j in (1, 2, 3)])
        caminos = defaultdict(list)       # (tray, sentido, método) -> recorridos válidos
        descartes = defaultdict(list)     # (tray, sentido, método) -> motivos
        S = np.linspace(0, 1, 41)
        for (tr, sen, rep_, paso), c in sorted(por.items()):
            L = ult.get(paso)
            if L is None:
                descartes[(tr, sen, "estereo")].append(f"rep {rep_}: sin LLEGO")
                continue
            t0, t1 = num(L["t_cmd"]), num(L["t_llego"])
            ts = est[(est[:, 0] >= t0) & (est[:, 0] <= t1), 0]
            if len(ts) < 5:
                descartes[(tr, sen, "estereo")].append(f"rep {rep_}: pocos estados")
                continue
            fk = np.array([br.fk(qi(t))[0] for t in ts])
            arco = np.r_[0, np.cumsum(np.linalg.norm(np.diff(fk, axis=0), axis=1))]
            if arco[-1] < 5:
                continue
            sarc = arco / arco[-1]
            # cada método por separado (nunca mezclados en un recorrido): estéreo con pares por stamp, PnP izquierda
            idx = emparejar(c["left"], c["right"], args.tol_par) if vis.B else []
            fuentes = {"estereo": [(c["left"][i][0], ("e", c["left"][i][1], c["right"][j][1])) for i, j, _ in idx],
                       "pnp_left": [(t, ("p", px, None)) for t, px in c["left"]]}
            for met, obs in fuentes.items():
                muestras = []
                for t, (tipo, pl_, pr_) in obs:
                    if not (t0 <= t <= t1):
                        continue
                    rl = vis.rect("left", pl_)
                    pc = vis.estereo(rl, vis.rect("right", pr_))[0] if tipo == "e" else vis.pnp("left", rl)[0]
                    if pc is None:
                        continue
                    _, _, M = br.fk(qi(t))
                    pm = aplicar(cbest, br.a_brazo(pc)) + M @ (br.pinza - cbest["off"])
                    muestras.append((float(np.interp(t, ts, sarc)), pm))
                if len(muestras) < 6:
                    descartes[(tr, sen, met)].append(f"rep {rep_}: {len(muestras)} muestras")
                    continue
                ss = np.array([x for x, _ in muestras])
                P = np.array([p for _, p in muestras])
                ss, inv = np.unique(np.round(ss, 4), return_inverse=True)        # muestras repetidas: promedio
                P = np.array([P[inv == u].mean(0) for u in range(len(ss))])
                huecos = np.diff(np.r_[0.0, ss, 1.0])
                if huecos.max() > args.hueco_max:
                    descartes[(tr, sen, met)].append(f"rep {rep_}: hueco de {100 * huecos.max():.0f} % del camino sin imágenes")
                    continue
                Pv = np.column_stack([np.interp(S, ss, P[:, j]) for j in range(3)])
                Pf = np.column_stack([np.interp(S, sarc, fk[:, j]) for j in range(3)])
                valido = (S >= ss.min()) & (S <= ss.max())
                caminos[(tr, sen, met)].append({"rep": rep_, "vision": Pv, "fk": Pf, "valido": valido, "n": len(muestras)})
        for (tr, sen, met), runs in sorted(caminos.items()):
            if len(runs) < 2:
                continue
            V = np.array([r["vision"] for r in runs])
            ok = np.all([r["valido"] for r in runs], axis=0)
            if ok.sum() < 5:
                continue
            Vm = V.mean(0)
            l = np.linalg.norm(V - Vm, axis=2)
            rt_s = l.mean(0) + 3 * l.std(0, ddof=1)
            Fm = np.array([r["fk"] for r in runs]).mean(0)
            at_fk = np.linalg.norm(Vm - Fm, axis=1)
            a_, b_ = Vm[ok][0], Vm[ok][-1]
            u = (b_ - a_) / max(np.linalg.norm(b_ - a_), 1e-9)
            rel = Vm - a_
            recta = np.linalg.norm(rel - np.outer(rel @ u, u), axis=1)
            suf = len(runs) >= min_rep
            nombre = f"{tr} {sen} {met}"
            res["T"][nombre] = {"reps": len(runs), "suficiente": suf, "min_rep": min_rep, "RT_arco": float(rt_s[ok].max()),
                                "desvio_fk_max": float(at_fk[ok].max()), "desvio_fk_medio": float(at_fk[ok].mean()),
                                "desvio_recta_max": float(recta[ok].max()), "descartes": descartes.get((tr, sen, met), []),
                                "muestras_por_rep": float(np.mean([r["n"] for r in runs]))}
            o = res["T"][nombre]
            say(f"   {tr} {sen:6s} {met:8s} {len(runs)}/{min_rep} rep. válidas ({o['muestras_por_rep']:.0f} muestras c/u): "
                f"RT_arco {o['RT_arco']:.1f}{'' if suf else ' (INSUFICIENTE: no informar)'}  desvío medido vs FK máx "
                f"{o['desvio_fk_max']:.1f} (medio {o['desvio_fk_medio']:.1f})  separación de la recta máx {o['desvio_recta_max']:.1f}")
            if o["descartes"]:
                say(f"        descartados: {'; '.join(o['descartes'][:5])}")
        if not res["T"]:
            mot = defaultdict(int)
            for v in descartes.values():
                for m in v:
                    mot[m.split(": ", 1)[1].split(" de ")[0] if ": " in m else m] += 1
            say(f"   sin resultados: {len(caminos)} grupos con < 2 recorridos válidos; descartes: {dict(mot)}")
        res["_caminos"] = {f"{k_[0]} {k_[1]} {k_[2]}": [{"vision": r["vision"].tolist(), "fk": r["fk"].tolist(),
                                                         "valido": r["valido"].tolist()} for r in v]
                           for k_, v in caminos.items() if k_[2] == "estereo" or not caminos.get((k_[0], k_[1], "estereo"))}

    # ---- figuras
    if not args.sin_figuras:
        figuras(out, res, fA, br, plan)
    caminos_json = res.pop("_caminos", None)
    if caminos_json:
        (out / "caminos.json").write_text(json.dumps(caminos_json))
    (out / "resumen.json").write_text(json.dumps(res, indent=1, default=lambda x: np.asarray(x).tolist()))
    (out / "informe.txt").write_text("\n".join(INFORME) + "\n")
    print(f"\nEscrito en {out}")


def figuras(out, res, fA, br, plan):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    if res.get("A"):
        fig, ax = plt.subplots(1, 3, figsize=(13, 4.2))
        for pose, o in res["A"].items():
            met = o["met"]
            if not met:
                continue
            xs = np.array([br.a_brazo(f["est"][met]) for f in fA if f["pose"] == pose])
            d = xs - xs.mean(0)
            for a, (i, j, nom) in zip(ax, ((0, 1, "x-y (de arriba)"), (0, 2, "x-z"), (1, 2, "y-z"))):
                a.scatter(d[:, i], d[:, j], s=14, label=f"{pose} RP {o['rp_vision']:.2f}")
                a.set_title(nom)
        for a in ax:
            a.set_aspect("equal")
            a.axhline(0, color="0.8", lw=0.6)
            a.axvline(0, color="0.8", lw=0.6)
            a.set_xlabel("mm respecto del baricentro")
        ax[0].legend(fontsize=7)
        fig.suptitle("Repetibilidad de pose (visión, bloque A)")
        fig.tight_layout()
        fig.savefig(out / "fig_repetibilidad.png", dpi=130)
        plt.close(fig)
    if res.get("M"):
        fig, ax = plt.subplots(1, 2, figsize=(12, 5))
        P = np.array([o["pedido"] for o in res["M"]])
        Q = np.array([o["medido"] for o in res["M"]])
        r_p = np.hypot(P[:, 0], P[:, 1])
        r_m = np.hypot(Q[:, 0], Q[:, 1])
        ax[0].quiver(P[:, 0], P[:, 1], Q[:, 0] - P[:, 0], Q[:, 1] - P[:, 1], angles="xy", scale_units="xy", scale=0.2)
        ax[0].scatter(P[:, 0], P[:, 1], s=10, c="k")
        ax[0].set_title("De arriba: pedido (punto) -> medido (flecha ×5)")
        ax[0].set_aspect("equal")
        ax[0].set_xlabel("x mm")
        ax[0].set_ylabel("y mm")
        ax[1].quiver(r_p, P[:, 2], r_m - r_p, Q[:, 2] - P[:, 2], angles="xy", scale_units="xy", scale=0.2)
        ax[1].scatter(r_p, P[:, 2], s=10, c="k")
        ax[1].set_title("De costado: r-z (flecha ×5)")
        ax[1].set_aspect("equal")
        ax[1].set_xlabel("r mm desde J1")
        ax[1].set_ylabel("z mm sobre la tapa")
        fig.tight_layout()
        fig.savefig(out / "fig_mapa.png", dpi=130)
        plt.close(fig)
    if res.get("_caminos"):
        n = len(res["_caminos"])
        fig, ax = plt.subplots(1, n, figsize=(4.2 * n, 4.2), squeeze=False)
        for a, (nom, runs) in zip(ax[0], sorted(res["_caminos"].items())):
            F0 = np.array(runs[0]["fk"])
            rz = np.ptp(np.hypot(F0[:, 0], F0[:, 1])) + np.ptp(F0[:, 2]) > 15   # si no, camino de J1: vista de arriba
            ej = (lambda P: (np.hypot(P[:, 0], P[:, 1]), P[:, 2])) if rz else (lambda P: (P[:, 0], P[:, 1]))
            for r in runs:
                V, ok = np.array(r["vision"]), np.array(r["valido"])
                h, v = ej(V)
                a.plot(h[ok], v[ok], lw=0.8, alpha=0.7)
            h, v = ej(np.array([r["fk"] for r in runs]).mean(0))
            a.plot(h, v, "k--", lw=1.2, label="FK encoders")
            a.set_title(nom + (f"  RT_arco {res['T'][nom]['RT_arco']:.1f}" if nom in res["T"] else ""), fontsize=9)
            a.set_xlabel("r mm" if rz else "x mm")
            a.set_ylabel("z mm" if rz else "y mm")
            a.set_aspect("equal")
            a.legend(fontsize=7)
        fig.suptitle("Trayectorias: medidas (color) y la que cree el robot (negro)")
        fig.tight_layout()
        fig.savefig(out / "fig_trayectorias.png", dpi=130)
        plt.close(fig)


if __name__ == "__main__":
    main()
