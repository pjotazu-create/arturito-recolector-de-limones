#!/usr/bin/env python3
"""30 PRUEBA FINAL DE PABLO (balancín de 95 mm): corre el plan de plan_prueba.py en el robot y registra todo (Pi 5, ROS 2 Jazzy, WROOM con el
firmware micro-ROS de ESTA carpeta: pio run -e ros, con la geometría de 95 mm en include/config.h).

Usa los comandos del firmware (h, mv, vel, mn, s) por /brazo/comando, lee
/brazo/estado (10 Hz: ángulos de los encoders, estado de cada articulación, ceros) y /brazo/respuesta (LLEGO, HOMING,
MV_ERROR), y las imágenes de las dos cámaras (/left|right/image_raw). En las capturas busca el ArUco de la muñeca
(DICT_4X4_50, ID 11) con refinamiento subpíxel y guarda las ESQUINAS en píxeles: la geometría (PnP, estéreo, marco
del brazo) la hace analizar_prueba.py después, así una calibración mejor sirve para datos viejos.

Antes:
  - el puente de la app PARADO (nadie más puede mandar a /brazo/comando); la visión prendida (start_limon.sh o
    arrancar_pi.sh sin el puente); el agente micro-ROS del brazo conectado;
  - brazo abajo y recogido si el plan empieza con "h" (el de plan_prueba.py sí), 12 V encendidos, seta a mano;
  - el área del cubo y del mapa libre (sin el arbolito).
Ctrl+C o cualquier corte del firmware: manda "s" (las tres se sostienen donde están), guarda y termina.

Guarda en ~/pruebas_30/<fecha>_<hora>/ : plan.json, meta.json (argumentos, camera_info), estado.csv, eventos.csv,
llegadas.csv (cada LLEGO), detecciones.csv (esquinas de cada marcador en cada imagen registrada) y fotos/.

Uso (en la Pi):
    python3 correr_prueba.py plan_verif.json --vel 0.5        # primero: vuelta de verificación, a media velocidad
    python3 correr_prueba.py plan.json                         # la prueba (vel 1, la de la cosecha)
    python3 correr_prueba.py plan.json --desde 120             # seguir después de un corte (el brazo en el reposo)
    python3 correr_prueba.py plan.json --simular               # sin robot ni ROS: brazo y cámaras simulados
"""
import argparse
import csv
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

try:
    import cv2
except ImportError:   # pragma: no cover
    cv2 = None

ANG = re.compile(r"q=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+);e=(\d),(\d),(\d);c=(\d)(\d)(\d)")
ERRORES = ("MV_ERROR", "HOMING_ERROR", "Fuera de", "J2 y J3 fuera", "Uso:", "Hardware sin", "J1 pasada",
           "Sobre la caja", ">> El camino recto sale", "Comando perdido", "sin cero")
REINTENTABLES = ("no quedan firmes", "no sigue la trayectoria", "se mueve al revés")
CAMPOS_DET = ["t", "stamp", "lado", "id", "fase", "paso", "bloque", "ciclo", "pose", "tray", "rep", "sentido"] + \
             [f"c{i}{e}" for i in range(4) for e in "xy"]
CAMPOS_LLEGO = ["paso", "sub", "bloque", "ciclo", "pose", "tray", "rep", "sentido", "captura", "calentamiento",
                "obj1", "obj2", "obj3", "q1", "q2", "q3", "e1", "e2", "e3", "t_cmd", "t_llego", "dur_s", "intentos"]


def detector_aruco(nombre="DICT_4X4_50"):
    """detectMarkers para OpenCV 4.6 (Pi) y >= 4.7 (ArucoDetector), con refinamiento subpíxel de las esquinas."""
    a = cv2.aruco
    dic = a.getPredefinedDictionary(getattr(a, nombre))
    par = a.DetectorParameters() if hasattr(a, "DetectorParameters") else a.DetectorParameters_create()
    par.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
    par.cornerRefinementWinSize = 5
    if hasattr(a, "ArucoDetector"):
        d = a.ArucoDetector(dic, par)
        return lambda g: d.detectMarkers(g)[:2]
    return lambda g: a.detectMarkers(g, dic, parameters=par)[:2]


def a_gris(m):
    """sensor_msgs/Image -> gris (uint8)."""
    a = np.frombuffer(m.data, np.uint8)
    if m.encoding in ("mono8", "8UC1"):
        return a.reshape(m.height, m.step)[:, :m.width]
    ch = 4 if m.encoding in ("bgra8", "rgba8") else 3
    img = a.reshape(m.height, m.step // ch, ch)[:, :m.width]
    cod = {"bgra8": cv2.COLOR_BGRA2GRAY, "rgba8": cv2.COLOR_RGBA2GRAY, "bgr8": cv2.COLOR_BGR2GRAY}.get(m.encoding,
                                                                                                    cv2.COLOR_RGB2GRAY)
    return cv2.cvtColor(img, cod)


class IoRos:
    """Transporte real: rclpy."""

    def __init__(self, prueba, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        self.rclpy, self.String = rclpy, String
        rclpy.init()
        self.n = Node("prueba_30")
        self.pub = self.n.create_publisher(String, "/brazo/comando", 10)
        self.n.create_subscription(String, "/brazo/estado", lambda m: prueba.al_estado(m.data, time.time()), 10)
        self.n.create_subscription(String, "/brazo/respuesta", lambda m: prueba.al_resp(m.data, time.time()), 50)
        for lado in ("left", "right"):
            self.n.create_subscription(
                Image, args.img.format(lado=lado),
                lambda m, l=lado: prueba.al_imagen(l, m, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time()),
                qos_profile_sensor_data)
            self.n.create_subscription(
                CameraInfo, args.info.format(lado=lado),
                lambda m, l=lado: prueba.al_info(l, {"width": m.width, "height": m.height, "K": list(m.k), "D": list(m.d),
                                                     "R": list(m.r), "P": list(m.p), "distortion_model": m.distortion_model}),
                10)

    def gris(self, m):
        return a_gris(m)

    def publicar(self, t):
        self.pub.publish(self.String(data=t))

    def girar(self, s):
        fin = time.time() + s
        while time.time() < fin:
            self.rclpy.spin_once(self.n, timeout_sec=0.02)

    def otros_publicadores(self):
        return self.n.count_publishers("/brazo/comando") - 1

    def cerrar(self):
        self.n.destroy_node()
        self.rclpy.shutdown()


class Prueba:
    def __init__(self, plan, out, args):
        self.plan, self.out, self.args = plan, out, args
        self.estado, self.q, self.e, self.c = None, None, None, None
        self.resp = []
        self.info = {}
        self.grabando = None        # dict con la fase y el paso mientras se registran imágenes
        self.vistos = {"left": 0, "right": 0}
        self.n_img = {"left": 0, "right": 0}
        self.t_img = {"left": 0.0, "right": 0.0}
        self.lados_px = []
        self.foto_pendiente = None
        self.detectar = detector_aruco(args.diccionario)
        (out / "fotos").mkdir(parents=True, exist_ok=True)
        self.f_est = open(out / "estado.csv", "w", newline="")
        self.w_est = csv.writer(self.f_est)
        self.w_est.writerow(["t", "q1", "q2", "q3", "e1", "e2", "e3", "ceros"])
        self.f_ev = open(out / "eventos.csv", "w", newline="")
        self.w_ev = csv.writer(self.f_ev)
        self.w_ev.writerow(["t", "tipo", "texto"])
        self.f_det = open(out / "detecciones.csv", "w", newline="")
        self.w_det = csv.writer(self.f_det)
        self.w_det.writerow(CAMPOS_DET)
        self.f_ll = open(out / "llegadas.csv", "w", newline="")
        self.w_ll = csv.writer(self.f_ll)
        self.w_ll.writerow(CAMPOS_LLEGO)
        self.io = None

    # ---- callbacks
    def al_estado(self, texto, t):
        self.estado = texto
        m = ANG.search(texto)
        if m:
            self.q = [float(m.group(i)) for i in (1, 2, 3)]
            self.e = [int(m.group(i)) for i in (4, 5, 6)]
            self.c = "".join(m.group(i) for i in (7, 8, 9))
            self.w_est.writerow([f"{t:.3f}", *self.q, *self.e, self.c])

    def al_resp(self, texto, t):
        for l in texto.splitlines():
            l = l.strip()
            if l:
                self.resp.append(l)
                self.w_ev.writerow([f"{t:.3f}", "resp", l])

    def al_info(self, lado, d):
        if lado not in self.info:
            self.info[lado] = d

    def al_imagen(self, lado, msg, stamp, t):
        self.n_img[lado] += 1
        self.t_img[lado] = t
        g = self.grabando
        if g is None:
            return
        gris = self.io.gris(msg)
        esq, ids = self.detectar(gris)
        if self.foto_pendiente and lado in self.foto_pendiente[1]:
            cv2.imwrite(str(self.out / "fotos" / f"{self.foto_pendiente[0]}_{lado}.png"), gris)
            self.foto_pendiente[1].discard(lado)
        if ids is None:
            return
        for i, c in zip(ids.ravel(), esq):
            if int(i) != self.args.id:
                continue
            c = c.reshape(4, 2)
            self.vistos[lado] += 1
            self.lados_px.append(float(np.linalg.norm(c[0] - c[1])))
            self.w_det.writerow([f"{t:.3f}", f"{stamp:.3f}", lado, int(i), g["fase"], g["paso"], g.get("bloque", ""),
                                 g.get("ciclo", ""), g.get("pose", ""), g.get("tray", ""), g.get("rep", ""),
                                 g.get("sentido", "")] + [f"{v:.3f}" for v in c.ravel()])

    # ---- utilidades
    def log(self, texto):
        print(texto, flush=True)
        self.w_ev.writerow([f"{time.time():.3f}", "nota", texto])

    def mandar(self, texto):
        self.resp.clear()
        self.io.publicar(texto)
        self.w_ev.writerow([f"{time.time():.3f}", "cmd", texto])
        print("  <<", texto, flush=True)

    def esperar(self, buenos, timeout):
        """Primera línea que empieza con algo de `buenos` o es un error. (línea, ok) o (None, False) si vence."""
        fin = time.time() + timeout
        while time.time() < fin:
            self.io.girar(0.05)
            while self.resp:
                l = self.resp.pop(0)
                if l.startswith(buenos):
                    return l, True
                if l.startswith(ERRORES) or any(e in l for e in ("MV_ERROR", "HOMING_ERROR", "sin cero")):
                    return l, False
        return None, False

    def flush(self):
        for f in (self.f_est, self.f_ev, self.f_det, self.f_ll):
            f.flush()

    def capturar(self, paso, i, fase, segundos=None):
        """Registra imágenes con el brazo quieto: --frames de cada lado (o `segundos`)."""
        self.io.girar(self.args.espera)
        meta = {c: paso.get(c, "") for c in ("bloque", "ciclo", "pose", "tray", "rep", "sentido")}
        v0 = dict(self.vistos)
        n0 = dict(self.n_img)
        self.lados_px = []
        if paso.get("_foto"):
            self.foto_pendiente = (f"{i:03d}_{paso.get('bloque', '')}{paso.get('ciclo', '')}_{paso.get('pose', '')}",
                                   {"left", "right"})
        self.grabando = {"fase": fase, "paso": i, **meta}
        fin = time.time() + (segundos or self.args.max_captura_s)
        while time.time() < fin:
            self.io.girar(0.05)
            if segundos is None and all(self.n_img[l] - n0[l] >= self.args.frames for l in ("left", "right")):
                break
        self.grabando, self.foto_pendiente = None, None
        dv = {l: self.vistos[l] - v0[l] for l in v0}
        dn = {l: self.n_img[l] - n0[l] for l in n0}
        px = f", lado {np.mean(self.lados_px):.0f} px" if self.lados_px else ""
        self.log(f"   foto {fase}: ID {self.args.id} en izq {dv['left']}/{dn['left']}, der {dv['right']}/{dn['right']}{px}")
        if dn["left"] == 0 and dn["right"] == 0:
            self.log("   ¡sin imágenes! ¿la visión está prendida? (--img)")
        return dv["left"] + dv["right"]

    def ir(self, i, paso):
        """Los mv del paso, esperando cada LLEGO. Devuelve True si llegó."""
        grabar = paso.get("captura") == "mov"
        for j, o in enumerate(paso["mv"]):
            cmd = "mv " + " ".join(f"{v:.2f}" for v in o)
            for intento in range(1, self.args.reintentos + 2):
                if grabar:
                    self.grabando = {"fase": "mov", "paso": i, **{c: paso.get(c, "") for c in
                                                                  ("bloque", "ciclo", "pose", "tray", "rep", "sentido")}}
                t_cmd = time.time()
                self.mandar(cmd)
                l, ok = self.esperar(("LLEGO,",), self.args.timeout)
                self.grabando = None
                if ok:
                    v = l.split(",")
                    q, e = [float(x) for x in v[2:5]], [float(x) for x in v[5:8]]
                    t = time.time()
                    self.w_ll.writerow([i, j] + [paso.get(c, "") for c in ("bloque", "ciclo", "pose", "tray", "rep",
                                                                            "sentido", "captura", "calentamiento")]
                                       + list(o) + q + e + [f"{t_cmd:.3f}", f"{t:.3f}", f"{t - t_cmd:.2f}", intento])
                    print(f"  >> LLEGO {q} err {e} ({t - t_cmd:.1f} s)", flush=True)
                    break
                if l and any(r in l for r in REINTENTABLES) and intento <= self.args.reintentos:
                    self.log(f"   corte reintentable ({l}): repito desde donde quedó")
                    self.io.girar(0.5)
                    continue
                self.mandar("s")
                self.log(f"CORTE en el paso {i} ({paso.get('etiqueta', '')}): {l or f'sin LLEGO en {self.args.timeout:.0f} s'}")
                return False
        return True

    # ---- la prueba
    def correr(self):
        a, pasos = self.args, self.plan["pasos"]
        reposo = self.plan["meta"]["reposo"]
        # estado de partida de cada paso (el último mv del paso anterior)
        inicio = [None] * len(pasos)
        s = None
        for k, p in enumerate(pasos):
            inicio[k] = s
            if p["tipo"] == "mv":
                s = p["mv"][-1]
            elif p["cmd"] == "h":
                s = None
        # fotos guardadas: la primera captura de cada pose de cada bloque
        vistas = set()
        for p in pasos:
            if p.get("captura") in ("quieto", "ruido"):
                clave = (p.get("bloque"), p.get("pose"))
                if clave not in vistas or a.fotos == "todas":
                    p["_foto"] = a.fotos != "no"
                    vistas.add(clave)

        fin = time.time() + 10
        while (self.q is None or not self.info.get("left")) and time.time() < fin:
            self.io.girar(0.2)
        if self.q is None:
            raise SystemExit(f"sin /brazo/estado en 10 s (¿agente micro-ROS?): {self.estado}")
        if len(self.info) < 2:
            self.log(f"aviso: camera_info solo de {list(self.info)} (el análisis puede usar --calib con left/right.yaml)")
        if hasattr(self.io, "otros_publicadores") and self.io.otros_publicadores() > 0 and not a.forzar:
            raise SystemExit("hay otro nodo publicando en /brazo/comando (¿el puente de la app?): pararlo o --forzar")
        if a.desde:
            s0 = inicio[a.desde]
            if s0 is None or max(abs(x - y) for x, y in zip(s0, reposo)) > 0.5:
                validos = [k for k in range(len(pasos)) if inicio[k] and max(abs(x - y) for x, y in zip(inicio[k], reposo)) <= 0.5]
                cerca = min(validos, key=lambda k: abs(k - a.desde)) if validos else None
                raise SystemExit(f"el paso {a.desde} no arranca desde el reposo: usar uno que sí (el más cercano: {cerca})")
            if self.c != "111" or max(abs(x - y) for x, y in zip(self.q, reposo)) > 3:
                raise SystemExit(f"para --desde el brazo tiene que estar en el reposo {reposo} con ceros: {self.estado}")
        elif pasos[0]["tipo"] != "cmd" or pasos[0]["cmd"] != "h":
            if self.c != "111" or max(abs(x - y) for x, y in zip(self.q, reposo)) > 3:
                raise SystemExit(f"el plan no empieza con 'h': el brazo tiene que estar en el reposo {reposo} con ceros")
        if not a.si:
            input(f"{len(pasos) - a.desde} pasos (~{self.plan['meta'].get('t_estimado_min', '?')} min). Área libre, seta a "
                  f"mano. Enter para empezar (Ctrl+C para salir) ")

        self.mandar(f"vel {a.vel:g}")
        self.io.girar(0.3)
        if a.muneca_cero:
            self.mandar("mn 0")
            self.esperar(("SERVO_LLEGO",), 8.0)
        t0 = time.time()
        ok = True
        try:
            for i in range(a.desde, len(pasos)):
                p = pasos[i]
                print(f"== [{i}/{len(pasos) - 1}] {p.get('etiqueta', '')}  ({(time.time() - t0) / 60:.1f} min)", flush=True)
                if p["tipo"] == "cmd":
                    self.mandar(p["cmd"])
                    l, bien = self.esperar((p["espera"],), a.timeout_homing)
                    if not bien:
                        self.mandar("s")
                        self.log(f"CORTE en {p['cmd']}: {l or 'no terminó a tiempo'}")
                        ok = False
                        break
                    self.log(f"   {l}")
                    self.io.girar(0.5)
                    if self.c != "111":
                        self.log(f"CORTE: después de {p['cmd']} los ceros son {self.c}")
                        ok = False
                        break
                    continue
                if not self.ir(i, p):
                    ok = False
                    break
                if p.get("captura") == "quieto":
                    self.capturar(p, i, "quieto")
                elif p.get("captura") == "ruido":
                    self.capturar(p, i, "ruido", segundos=p.get("segundos", 10.0))
                self.flush()
        except KeyboardInterrupt:
            self.mandar("s")
            self.log("Ctrl+C: 's' (las tres se sostienen donde están)")
            ok = False
        finally:
            self.mandar("vel 1")
            self.io.girar(0.3)
            self.flush()
        self.log(f"{'TERMINADA' if ok else 'CORTADA'} en {(time.time() - t0) / 60:.1f} min. Datos en {self.out}")
        return ok

    def cerrar(self):
        meta = {"args": vars(self.args), "camera_info": self.info, "inicio": time.strftime("%Y-%m-%d %H:%M:%S")}
        (self.out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
        for f in (self.f_est, self.f_ev, self.f_det, self.f_ll):
            f.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plan")
    ap.add_argument("--salida", default="~/pruebas_30", help="carpeta base (def. ~/pruebas_30)")
    ap.add_argument("--desde", type=int, default=0, help="seguir desde este paso (tiene que arrancar en el reposo)")
    ap.add_argument("--vel", type=float, default=1.0, help="factor de velocidad de los mv (vel del firmware; def. 1)")
    ap.add_argument("--frames", type=int, default=10, help="imágenes de cada cámara por captura quieto (def. 10)")
    ap.add_argument("--espera", type=float, default=1.0, help="s quieto después del LLEGO antes de las fotos (def. 1)")
    ap.add_argument("--max-captura-s", type=float, default=4.0)
    ap.add_argument("--timeout", type=float, default=60.0, help="s máximos por mv (def. 60)")
    ap.add_argument("--timeout-homing", type=float, default=240.0)
    ap.add_argument("--reintentos", type=int, default=1, help="reintentos de un mv cortado por atraso (def. 1)")
    ap.add_argument("--id", type=int, default=11, help="ID del ArUco de la muñeca (def. 11)")
    ap.add_argument("--diccionario", default="DICT_4X4_50")
    ap.add_argument("--img", default="/{lado}/image_raw", help="tópico de imagen (def. /{lado}/image_raw)")
    ap.add_argument("--info", default="/{lado}/camera_info")
    ap.add_argument("--calib", help="carpeta con left.yaml y right.yaml para copiar junto a los datos")
    ap.add_argument("--fotos", choices=("primera", "todas", "no"), default="primera",
                    help="guardar las imágenes: la primera captura de cada pose (def.), todas o ninguna")
    ap.add_argument("--sin-muneca-cero", dest="muneca_cero", action="store_false", help="no mandar 'mn 0' al empezar")
    ap.add_argument("--forzar", action="store_true", help="seguir aunque otro nodo publique en /brazo/comando")
    ap.add_argument("--si", action="store_true", help="no pedir Enter")
    ap.add_argument("--simular", action="store_true", help="brazo y cámaras simulados (simulador.py), sin ROS")
    args = ap.parse_args()

    plan = json.loads(Path(args.plan).read_text())
    out = Path(args.salida).expanduser() / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    (out / "plan.json").write_text(json.dumps(plan))
    if args.calib:
        import shutil
        for s in ("left.yaml", "right.yaml"):
            shutil.copy(Path(args.calib).expanduser() / s, out / s)
    for m in (Path.home() / "fotos_aruco" / "medidas_marcador.json",):
        if m.exists():
            (out / m.name).write_text(m.read_text())
    pr = Prueba(plan, out, args)
    if args.simular:
        sys.path.insert(0, str(Path(__file__).absolute().parent))
        from simulador import IoSimulado
        pr.io = IoSimulado(pr, plan)
    else:
        pr.io = IoRos(pr, args)
    try:
        ok = pr.correr()
    finally:
        pr.cerrar()
        if hasattr(pr.io, "cerrar"):
            pr.io.cerrar()
    print(f"\nAnalizar: python3 analizar_prueba.py {out}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
