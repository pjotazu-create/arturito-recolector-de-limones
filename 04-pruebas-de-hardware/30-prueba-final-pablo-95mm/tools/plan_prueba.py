#!/usr/bin/env python3
"""30 PRUEBA FINAL DE PABLO (balancín de 95 mm): plan de la prueba de trayectoria, control, repetibilidad, exactitud
y alcance con el ArUco de la muñeca (ID 11).

Solo planea (no mueve nada): corre en la notebook o en la Pi. Usa SOLO tools/cinematica95.py de esta carpeta, que lee
include/config.h (límites, franja, caja, zona plegada, aproximación): cada mv se valida con las MISMAS reglas que
comandoMv() del firmware, en recta y con el punto previo de la aproximación, más los choques del modelo para cualquier
J1 del camino. Si el ESP32 tuviera que buscar un punto intermedio, el plan lo rechaza. No depende de 20.

Bloques (ISO 9283 como referencia; los puntos se dan para la PUNTA, en el marco del robot de cinematica95.py):
  R  ruido de la visión: el brazo quieto en P1, --ruido-s segundos de fotos (al principio y al final: deriva).
  A  repetibilidad y exactitud de pose: los 5 puntos ISO de un cubo (P1 centro; P2..P5 en el plano diagonal, al 10 %
     de las esquinas), --ciclos veces. Cada visita es IDA Y VUELTA al reposo (reposo -> girar J1 recogido -> Pi ->
     foto -> recoger -> reposo), siempre por el mismo camino. Homing real ("h") cada --homing-cada ciclos.
  M  mapa / alcance: una grilla r x ángulo x z (y puntos al borde del alcance) recorrida una vez, en serpentina.
     Da la exactitud en todo el volumen y los datos para ajustar el desplazamiento del marcador y la cámara.
  T  trayectorias: T1 P2->P4 y T2 P3->P5 (las diagonales: mueven LAS TRES, J1 ~8°), T3 P2->P3 (solo J1), T4 solo J2
     y T5 solo J3 (desde P1, J1 quieta: el cuatro barras nuevo por separado), --tray-rep veces cada una, ida y vuelta,
     filmando el marcador durante el movimiento.
  C  canastas (aparte, `--bloques C`): reposo -> canasta de atrás (130, 5, 36) pasando por J1 108 -> foto -> vuelta ->
     canasta del frente (90, 5, 36) -> foto -> reposo. Mide dónde queda la pinza para soltar (altura de la boca).
  H  homing aparte (ISO: separar el efecto del cero): --homing-rep veces "h" -> reposo -> P1 (foto) -> reposo. Comparar
     con el bloque A corrido con --homing-cada 0 (repetibilidad SIN volver a tomar el cero).

Uso:
    python3 tools/plan_prueba.py > plan.json                              # todo, con lo de abajo por defecto
    python3 tools/plan_prueba.py --ciclos 1 --tray-rep 1 > plan_verif.json # vuelta de verificación (¿se ve el marcador?)
    python3 tools/plan_prueba.py --bloques RA --ciclos 30 --homing-cada 0 > plan_a1.json   # ISO A1: 30 ciclos sin "h"
    python3 tools/plan_prueba.py --bloques H --homing-rep 10 > plan_h.json                 # A2: efecto del homing
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

AQUI = Path(__file__).absolute().parent
sys.path.insert(0, str(AQUI))
import cinematica95 as k  # noqa: E402


def xyz_de(r, a, z):
    """r (mm desde J1), a (° reales: 0 = izquierda del robot, 90 = al frente), z (mm sobre la tapa) -> x, y, z."""
    return [-r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z]


def puntos_iso(c, lado):
    """Cubo de lado `lado` con centro c = (r, a, z) y ejes radial / tangencial / vertical. ISO 9283: P1 en el centro,
    P2..P5 en el plano diagonal que contiene la arista de abajo-cerca y la de arriba-lejos, a 10 % de la diagonal de
    las esquinas (es decir a ±0,4·lado del centro en cada eje)."""
    r, a, z = c
    d = 0.4 * lado
    x0 = xyz_de(r, a, z)
    ur = [-math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0]       # radial (hacia afuera)
    ut = [math.sin(math.radians(a)), math.cos(math.radians(a)), 0.0]        # tangencial (J1 creciente)
    def p(sr, st, sz):
        return [x0[i] + sr * d * ur[i] + st * d * ut[i] + (sz * d if i == 2 else 0.0) for i in range(3)]
    return {"P1": p(0, 0, 0), "P2": p(-1, -1, -1), "P3": p(-1, +1, -1), "P4": p(+1, +1, +1), "P5": p(+1, -1, +1)}


class Planificador:
    def __init__(self, reposo, recoger):
        self.k = k
        self.reposo = tuple(reposo)
        self.recoger = recoger
        self.s = None
        self.pasos, self.avisos = [], []

    def q_de(self, xyz):
        q, mot = self.k.inversa(*xyz)
        if q is None or mot:
            return None, mot
        return [round(v, 2) for v in q], []

    def _mv(self, o, **meta):
        if meta.get("captura") is None and max(abs(a - b) for a, b in zip(o, self.s)) <= 0.05:
            return True, []   # ya está ahí
        o = tuple(round(v, 2) for v in o)            # lo que se manda (mv con 2 decimales) es lo que se valida
        av = self.k.camino_libre(self.s, o)          # las reglas de comandoMv() + choques del modelo
        if av:
            return False, av
        self.pasos.append({"tipo": "mv", "mv": [list(o)], **meta})
        self.s = o
        return True, []

    def ir(self, o, captura=None, **meta):
        """A los ángulos o. Si cambia J1 y recoger: primero recoge (J2/J3 del reposo) y gira J1 ahí."""
        if self.recoger and abs(o[0] - self.s[0]) > 0.05:
            for paso in ((self.s[0], self.reposo[1], self.reposo[2]), (o[0], self.reposo[1], self.reposo[2])):
                if max(abs(a - b) for a, b in zip(paso, self.s)) > 0.05:
                    extra = {c: meta[c] for c in ("bloque", "ciclo", "pose") if c in meta}
                    ok, av = self._mv(paso, etiqueta=f"recoger/girar J1 ({meta.get('etiqueta', '')})", **extra)
                    if not ok:
                        return False, av
        return self._mv(o, captura=captura, **meta)

    def homing(self, **meta):
        """"h" y después el reposo (validado como cualquier mv, desde donde deja el homing)."""
        if self.s is not None and self.s[1] > self.k.CFG["HOMING_Q2_MAX_ARRANQUE"] - 1.0:
            raise SystemExit(f"homing con J2 en {self.s[1]:.1f}°: el firmware lo rechaza (máx. "
                             f"{self.k.CFG['HOMING_Q2_MAX_ARRANQUE']:.0f}°)")
        self.pasos.append({"tipo": "cmd", "cmd": "h", "espera": "HOMING,", **meta})
        self.s = tuple(self.k.HOMING_POSE)
        ok, av = self._mv(self.reposo, etiqueta="reposo después del homing", **{c: meta[c] for c in ("bloque", "ciclo") if c in meta})
        if not ok:
            raise SystemExit(f"del homing {self.s} al reposo {self.reposo}: {'; '.join(av)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bloques", default="RAMT", help="qué bloques y en qué orden (def. RAMT)")
    ap.add_argument("--centro", nargs=3, type=float, default=[560.0, 30.0, 155.0], metavar=("R", "ANG", "Z"),
                    help="centro del cubo ISO: r mm, ángulo real ° (0 izq., 90 frente), z mm sobre la tapa (def. 560 30 155)")
    ap.add_argument("--lado", type=float, default=110.0, help="lado del cubo ISO en mm (def. 110)")
    ap.add_argument("--ciclos", type=int, default=10, help="ciclos del bloque A (def. 10; ISO 30)")
    ap.add_argument("--calentar", type=int, default=1, help="ciclos de calentamiento del bloque A, no se analizan (def. 1)")
    ap.add_argument("--homing-cada", type=int, default=5, help="'h' real cada N ciclos del bloque A (0 = nunca; def. 5)")
    ap.add_argument("--mapa-r", nargs="+", type=float, default=[480.0, 560.0, 640.0])
    ap.add_argument("--mapa-a", nargs="+", type=float, default=[15.0, 30.0, 45.0])
    ap.add_argument("--mapa-z", nargs="+", type=float, default=[100.0, 170.0, 240.0])
    ap.add_argument("--alcance", action="store_true", default=True, help="agregar puntos al borde del alcance (def. sí)")
    ap.add_argument("--sin-alcance", dest="alcance", action="store_false")
    ap.add_argument("--tray-rep", type=int, default=10, help="repeticiones de cada trayectoria del bloque T (def. 10)")
    ap.add_argument("--ruido-s", type=float, default=10.0, help="segundos de fotos quieto en el bloque R (def. 10)")
    ap.add_argument("--homing-rep", type=int, default=10, help="repeticiones del bloque H (def. 10)")
    ap.add_argument("--j-solo", nargs=2, type=float, default=[8.0, 10.0], metavar=("DJ2", "DJ3"),
                    help="recorrido de T4 (solo J2) y T5 (solo J3) desde P1, en ° (def. 8 10)")
    ap.add_argument("--reposo", type=str, default=None, help='"q1 q2 q3" del reposo (def. 3 14 35, cinematica95.REPOSO)')
    ap.add_argument("--sin-homing-inicial", action="store_true", help="no empezar con 'h' (el brazo ya tiene cero)")
    ap.add_argument("--sin-recoger", action="store_true", help="no recoger el brazo para girar J1 (no recomendado)")
    args = ap.parse_args()

    reposo = [float(v) for v in args.reposo.split()] if args.reposo else list(k.REPOSO)
    if k.problemas(*reposo):
        raise SystemExit(f"reposo {reposo} no sirve: {'; '.join(k.problemas(*reposo))}")
    if min(args.ciclos, args.tray_rep, args.homing_rep) < 1 or args.calentar < 0 or args.homing_cada < 0:
        raise SystemExit("--ciclos, --tray-rep y --homing-rep >= 1; --calentar y --homing-cada >= 0")
    pl = Planificador(reposo, not args.sin_recoger)
    pl.s = tuple(reposo)

    iso = puntos_iso(args.centro, args.lado)
    poses = {}
    for n, xyz in iso.items():
        q, mot = pl.q_de(xyz)
        if q is None:
            raise SystemExit(f"{n} {[round(v) for v in xyz]} no sirve: {'; '.join(mot)}. Mover --centro o achicar --lado")
        poses[n] = {"xyz": [round(v, 1) for v in xyz], "q": q, "bloque": "A"}

    # mapa: serpentina en ángulo -> r -> z
    mapa = []
    for i, a in enumerate(args.mapa_a):
        rs = args.mapa_r if i % 2 == 0 else args.mapa_r[::-1]
        for j, r in enumerate(rs):
            zs = args.mapa_z if (i * len(rs) + j) % 2 == 0 else args.mapa_z[::-1]
            for z in zs:
                mapa.append((r, a, z))
    if args.alcance:   # al borde del alcance: el r más grande que la IK acepta, en el ángulo del centro
        a = args.centro[1]
        for z in args.mapa_z:
            lo, hi = 300.0, 800.0
            for _ in range(30):
                mid = (lo + hi) / 2
                q, mot = k.inversa(*xyz_de(mid, a, z))
                lo, hi = (mid, hi) if (q is not None and not mot) else (lo, mid)
            if lo > 300.0:
                mapa.append((math.floor(lo) - 5.0, a, z))
    m_ok = 0
    for n_m, (r, a, z) in enumerate(mapa, 1):
        xyz = xyz_de(r, a, z)
        q, mot = pl.q_de(xyz)
        nombre = f"M{n_m:02d}"
        if q is None:
            pl.avisos.append(f"{nombre} (r {r:.0f}, a {a:.0f}°, z {z:.0f}) fuera: {'; '.join(mot)}")
            continue
        poses[nombre] = {"xyz": [round(v, 1) for v in xyz], "q": q, "bloque": "M", "r": r, "a": a, "z": z}
        m_ok += 1

    # T4 / T5: J1 y la otra quietas en P1 (articulares: el punto pedido es la FK)
    q1p = poses["P1"]["q"]
    for nom, j, d in (("J2", 1, args.j_solo[0]), ("J3", 2, args.j_solo[1])):
        for suf, sg in (("a", -0.5), ("b", +0.5)):
            q = list(q1p)
            q[j] = round(q[j] + sg * d, 2)
            mot = k.problemas(*q)
            if mot:
                raise SystemExit(f"T solo {nom} ({suf}) {q}: {'; '.join(mot)}. Achicar --j-solo")
            poses[f"{nom}{suf}"] = {"xyz": [round(v, 1) for v in k.directa(*q)[0]], "q": q, "bloque": "T"}
    tray = {"T1": ("P2", "P4"), "T2": ("P3", "P5"), "T3": ("P2", "P3"), "T4": ("J2a", "J2b"), "T5": ("J3a", "J3b")}

    # ---- secuencia
    def ir_o_salir(o, **meta):
        ok, av = pl.ir(o, **meta)
        if not ok:
            raise SystemExit(f"{meta.get('etiqueta', '')}: sin camino ({'; '.join(av)})")

    if not args.sin_homing_inicial:
        pl.s = None
        pl.homing(bloque="0", etiqueta="homing inicial")
    else:
        pl.pasos.append({"tipo": "inicio", "q": list(reposo), "bloque": "0", "etiqueta": "el brazo tiene que estar en el reposo"})
    for b in args.bloques.upper():
        if b == "R":
            ir_o_salir(poses["P1"]["q"], captura="ruido", bloque="R", pose="P1", etiqueta="ruido en P1",
                       segundos=args.ruido_s)
            ir_o_salir(reposo, bloque="R", etiqueta="reposo")
        elif b == "C":
            ang = (k.CFG["J1_MAX_NORMAL"] - k.CFG["MARGEN_LIMITE"],) + tuple(k.CANASTA[1:])
            for n, q in (("canasta 130", k.CANASTA), ("canasta 90", k.CANASTA_90)):
                poses[n] = {"xyz": [round(v, 1) for v in k.directa(*q)[0]], "q": list(q), "bloque": "C"}
            pl_r = pl.recoger
            pl.recoger = False      # J2/J3 primero a la pose de soltar (con J1 donde está), después J1
            ir_o_salir((pl.s[0],) + tuple(k.CANASTA[1:]), bloque="C", etiqueta="J2/J3 a la pose de soltar")
            ir_o_salir(ang, bloque="C", etiqueta="J1 a 108 plegado")
            ir_o_salir(k.CANASTA, captura="quieto", bloque="C", pose="canasta 130", etiqueta="canasta 130")
            ir_o_salir(ang, bloque="C", etiqueta="vuelta a J1 108")
            ir_o_salir(k.CANASTA_90, captura="quieto", bloque="C", pose="canasta 90", etiqueta="canasta 90")
            pl.recoger = pl_r
            ir_o_salir(reposo, bloque="C", etiqueta="reposo")
        elif b == "H":
            for c in range(1, args.homing_rep + 1):
                pl.homing(bloque="H", ciclo=c, etiqueta=f"H homing {c}")
                ir_o_salir(poses["P1"]["q"], captura="quieto", bloque="H", ciclo=c, pose="P1", etiqueta=f"H c{c} P1")
                ir_o_salir(reposo, bloque="H", ciclo=c, etiqueta=f"H c{c} -> reposo")
        elif b == "A":
            total = args.calentar + args.ciclos
            for c in range(1, total + 1):
                if args.homing_cada and c > args.calentar + 1 and (c - args.calentar - 1) % args.homing_cada == 0:
                    pl.homing(bloque="A", ciclo=c, etiqueta=f"homing antes del ciclo {c}")
                for n in ("P1", "P2", "P3", "P4", "P5"):
                    ok, av = pl.ir(poses[n]["q"], captura="quieto", bloque="A", ciclo=c, pose=n,
                                   calentamiento=c <= args.calentar, etiqueta=f"A c{c} {n}")
                    if not ok:
                        raise SystemExit(f"no hay camino a {n}: {av}")
                    ok, av = pl.ir(reposo, bloque="A", ciclo=c, pose=n, etiqueta=f"A c{c} {n} -> reposo")
                    if not ok:
                        raise SystemExit(f"no hay camino de {n} al reposo: {av}")
        elif b == "M":
            for n, d in poses.items():
                if d["bloque"] != "M":
                    continue
                ok, av = pl.ir(d["q"], captura="quieto", bloque="M", pose=n, etiqueta=f"mapa {n}")
                if not ok:
                    pl.avisos.append(f"{n}: sin camino ({'; '.join(av)}), salteado")
            ir_o_salir(reposo, bloque="M", etiqueta="reposo")
        elif b == "T":
            for t, (a_, b_) in tray.items():
                qa, qb = poses[a_]["q"], poses[b_]["q"]
                ok, av = pl.ir(qa, captura="quieto", bloque="T", tray=t, rep=0, sentido="inicio", pose=a_,
                               etiqueta=f"{t} al inicio")
                if not ok:
                    raise SystemExit(f"{t}: {av}")
                for rep in range(1, args.tray_rep + 1):
                    for sentido, o, n in (("ida", qb, b_), ("vuelta", qa, a_)):
                        ok, av = pl._mv(o, captura="mov", bloque="T", tray=t, rep=rep, sentido=sentido, pose=n,
                                        etiqueta=f"{t} rep {rep} {sentido}")
                        if not ok:
                            raise SystemExit(f"{t} {sentido}: {av}")
                ir_o_salir(reposo, bloque="T", etiqueta="reposo")
        else:
            raise SystemExit(f"bloque desconocido: {b}")

    n_mv = sum(len(s["mv"]) for s in pl.pasos if s["tipo"] == "mv")
    n_fotos = sum(1 for s in pl.pasos if s.get("captura") in ("quieto", "ruido"))
    t_est = n_mv * 9.0 + n_fotos * 3.0 + sum(40.0 for s in pl.pasos if s["tipo"] == "cmd")   # ~9 s por mv (medido 18/11: 5-15 s)
    meta = {"version": 2, "geometria": "balancin 95 mm (cinematica95.py)", "reposo": reposo,
            "config_h_sha256": hashlib.sha256(k.CONFIG_H.read_bytes()).hexdigest(), "homing_pose": list(k.HOMING_POSE), "centro": args.centro, "lado": args.lado,
            "ciclos": args.ciclos, "calentar": args.calentar, "homing_cada": args.homing_cada,
            "tray": {t: list(v) for t, v in tray.items()}, "tray_rep": args.tray_rep,
            "pinza_mm": list(k.PINZA), "n_mv": n_mv, "t_estimado_min": round(t_est / 60, 1)}
    json.dump({"meta": meta, "poses": poses, "pasos": pl.pasos}, sys.stdout, indent=1)
    print(file=sys.stderr)
    for n in ("P1", "P2", "P3", "P4", "P5"):
        print(f"# {n} xyz {poses[n]['xyz']} -> q {poses[n]['q']}", file=sys.stderr)
    print(f"# mapa: {m_ok} de {len(mapa)} puntos con IK", file=sys.stderr)
    for a in pl.avisos:
        print(f"# aviso: {a}", file=sys.stderr)
    print(f"# {len(pl.pasos)} pasos, {n_mv} mv, {n_fotos} capturas quieto; ~{t_est / 60:.0f} min", file=sys.stderr)


if __name__ == "__main__":
    main()
