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
Seguridad (revisada el 15/12):
  - antes de mover: el plan se vuelve a validar acá con tools/cinematica95.py (que lee include/config.h): valores
    finitos, solo "h" y "mv", cada camino con las reglas de comandoMv() y sin choques del modelo; y el config.h tiene
    que ser el mismo con el que se planeó (sha256);
  - "vel" y "mn 0" se confirman con la respuesta del firmware; si no, no arranca;
  - cada LLEGO tiene que corresponder al mv mandado (q + e = objetivo) y con |e| chico; HOMING_ERROR nunca cuenta como
    éxito; después de cada "h" se revisan ceros y pose con un estado NUEVO;
  - no reintenta por defecto (--reintentos 0); con --reintentos N solo repite "no quedan firmes" (nunca "no sigue la
    trayectoria" ni un movimiento al revés);
  - cualquier excepción, Ctrl+C o SIGTERM: manda "s" (tres veces) ANTES de cerrar ROS, guarda y termina;
  - otro publicador en /brazo/comando se revisa al empezar, después del Enter y antes de cada paso;
  - si el programa muere a mitad de un mv, el firmware termina ESE mv y se queda sosteniendo (no sigue solo).

Guarda en ~/pruebas_30/<fecha>_<hora>/ : plan.json, meta.json (argumentos, camera_info), estado.csv, eventos.csv,
llegadas.csv (cada LLEGO), detecciones.csv (esquinas de cada marcador en cada imagen registrada) y fotos/.

Uso (en la Pi):
    python3 correr_prueba.py plan_verif.json --vel 0.5        # primero: vuelta de verificación, a media velocidad
    python3 correr_prueba.py plan.json                         # la prueba (vel 1, la de la cosecha)
    python3 correr_prueba.py plan.json --desde N               # seguir después de un corte: N = el paso que indica
                                                               # el mensaje del corte (tiene que arrancar en el reposo)
    python3 correr_prueba.py plan.json --simular               # sin robot ni ROS: brazo y cámaras simulados
"""
import argparse
import csv
import hashlib
import json
import math
import re
import signal
import sys
import time
from pathlib import Path

import numpy as np

try:
    import cv2
except ImportError:   # pragma: no cover
    cv2 = None

ANG = re.compile(r"q=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+);e=(\d),(\d),(\d);c=(\d)(\d)(\d)")
ERRORES = ("MV_ERROR", "HOMING_ERROR", "Fuera de", "J2 y J3 fuera", "J2 y J3 necesitan", "Uso:", "Hardware sin",
           "J1 pasada", "Sobre la caja", ">> El camino recto sale", "Comando perdido", "Comando desconocido",
           ">> mv CORTADO", ">> Homing CORTADO", ">> FRANJA", ">> CAJA", ">> PLEGADO", "Homing:")
ERRORES_EN = ("MV_ERROR", "HOMING_ERROR", " CORTADA:")
# rechazo de un comando por falta de cero ("J2 sin cero: primero "h"."). OJO: el homing normal avisa ">> Alguna sin
# cero: bajan juntas..." y eso NO es un error (2.a revisión del 15/12)
ERROR_RE = re.compile(r"^J[123] sin cero:")
QUIETA = (2, 3, 4)          # e del estado: llegó, firme, frenada (1 = todavía yendo; 0 suelta; 5, 6 moviéndose)
REINTENTABLES = ("no quedan firmes",)          # nunca "no sigue la trayectoria" ni "se mueve al revés"
E_MAX_LLEGO = 1.0                               # ° de |error| máximo aceptado en un LLEGO
AQUI = Path(__file__).absolute().parent
CAMPOS_DET = ["t", "stamp", "lado", "id", "fase", "paso", "bloque", "ciclo", "pose", "tray", "rep", "sentido"] + \
             [f"c{i}{e}" for i in range(4) for e in "xy"]
CAMPOS_LLEGO = ["paso", "sub", "bloque", "ciclo", "pose", "tray", "rep", "sentido", "captura", "calentamiento",
                "obj1", "obj2", "obj3", "q1", "q2", "q3", "e1", "e2", "e3", "t_cmd", "t_llego", "dur_s", "intentos"]


def detector_aruco(nombre="DICT_4X4_50"):
    """detectMarkers para OpenCV 4.6 (Pi) y >= 4.7 (ArucoDetector), con refinamiento subpíxel de las esquinas."""
    a = cv2.aruco
    dic = a.getPredefinedDictionary(getattr(a, nombre))
    # OpenCV 4.6 tiene las dos, pero DetectorParameters() ahí termina en un segfault (revisión del 15/12): la API
    # nueva solo si también está ArucoDetector (>= 4.7)
    nueva = hasattr(a, "ArucoDetector")
    par = a.DetectorParameters() if nueva else a.DetectorParameters_create()
    par.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
    par.cornerRefinementWinSize = 5
    if nueva:
        d = a.ArucoDetector(dic, par)
        return lambda g: d.detectMarkers(g)[:2]
    return lambda g: a.detectMarkers(g, dic, parameters=par)[:2]


CANALES = {"mono8": 1, "8UC1": 1, "bgr8": 3, "rgb8": 3, "8UC3": 3, "bgra8": 4, "rgba8": 4}
A_GRIS = {"bgr8": "COLOR_BGR2GRAY", "8UC3": "COLOR_BGR2GRAY", "rgb8": "COLOR_RGB2GRAY", "bgra8": "COLOR_BGRA2GRAY",
          "rgba8": "COLOR_RGBA2GRAY"}


def a_gris(m):
    """sensor_msgs/Image -> gris (uint8). Respeta step (relleno por fila); otro encoding: ValueError."""
    ch = CANALES.get(m.encoding)
    if ch is None:
        raise ValueError(f"encoding de imagen no soportado: {m.encoding}")
    if m.step < m.width * ch or len(m.data) < m.step * m.height:
        raise ValueError(f"imagen inconsistente: {m.width}x{m.height} {m.encoding} step {m.step}, {len(m.data)} bytes")
    a = np.frombuffer(m.data, np.uint8)[:m.step * m.height].reshape(m.height, m.step)[:, :m.width * ch]
    if ch == 1:
        return a
    return cv2.cvtColor(np.ascontiguousarray(a.reshape(m.height, m.width, ch)), getattr(cv2, A_GRIS[m.encoding]))


class IoRos:
    """Transporte real: rclpy."""

    def __init__(self, prueba, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from std_msgs.msg import String
        self.rclpy, self.String = rclpy, String
        try:   # sin los manejadores de señales de rclpy: Ctrl+C y SIGTERM los maneja este programa (mandar "s" antes)
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        except (ImportError, TypeError):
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


class Abortar(Exception):
    """Corte de la prueba: se manda "s" y se termina."""


def validar_plan(plan, k):
    """Vuelve a validar el plan con las reglas del firmware (cinematica95 lee include/config.h). Lista de problemas."""
    mal = []
    meta = plan.get("meta", {})
    if meta.get("version", 1) < 2:
        mal.append("plan viejo (versión 1): volver a generarlo con plan_prueba.py")
    sha = hashlib.sha256(k.CONFIG_H.read_bytes()).hexdigest()
    if not meta.get("config_h_sha256"):
        mal.append("el plan no dice con qué include/config.h se hizo: volver a generarlo con plan_prueba.py")
    elif meta["config_h_sha256"] != sha:
        mal.append("include/config.h cambió desde que se hizo el plan: volver a generarlo (y flashear ese config.h)")
    reposo = meta.get("reposo")
    if not reposo or len(reposo) != 3 or not all(math.isfinite(float(v)) for v in reposo) or k.problemas(*reposo):
        mal.append(f"reposo inválido: {reposo}")
    s = None
    for i, p in enumerate(plan.get("pasos", [])):
        t = p.get("tipo")
        if t == "inicio":
            s = tuple(p["q"])
        elif t == "cmd":
            if p.get("cmd") != "h":
                mal.append(f"paso {i}: comando no permitido {p.get('cmd')!r} (solo 'h' y mv)")
            s = tuple(k.HOMING_POSE)
        elif t == "mv":
            for o in p.get("mv", []):
                try:
                    o = tuple(float(v) for v in o)
                except (TypeError, ValueError):
                    o = ()
                if len(o) != 3 or not all(map(math.isfinite, o)):
                    mal.append(f"paso {i}: mv inválido {o}")
                    s = None
                    continue
                mot = k.problemas(*o) if s is None else k.camino_libre(s, o)
                if mot:
                    mal.append(f"paso {i} ({p.get('etiqueta', '')}): {'; '.join(mot)}")
                s = o
        else:
            mal.append(f"paso {i}: tipo desconocido {t!r}")
    return mal


class Prueba:
    def __init__(self, plan, out, args):
        self.plan, self.out, self.args = plan, out, args
        self.t_inicio = time.strftime("%Y-%m-%d %H:%M:%S")
        self.estado, self.q, self.e, self.c, self.t_estado = None, None, None, None, 0.0
        self.resp = []
        self.info = {}
        self.grabando = None        # dict con la fase y el paso mientras se registran imágenes
        self.vistos = {"left": 0, "right": 0}
        self.n_img = {"left": 0, "right": 0}
        self.t_img = {"left": 0.0, "right": 0.0}
        self.err_img = 0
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
            self.t_estado = t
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
        try:
            gris = self.io.gris(msg)
        except ValueError as ex:
            self.err_img += 1
            if self.err_img <= 3:
                self.log(f"   imagen descartada ({lado}): {ex}")
            return
        esq, ids = self.detectar(gris)
        if self.foto_pendiente and lado in self.foto_pendiente[1]:
            cv2.imwrite(str(self.out / "fotos" / f"{self.foto_pendiente[0]}_{lado}.png"), gris)
            self.foto_pendiente[1].discard(lado)
        g["img_" + lado] = g.get("img_" + lado, 0) + 1
        if ids is None:
            return
        for i, c in zip(ids.ravel(), esq):
            if int(i) != self.args.id:
                continue
            c = c.reshape(4, 2)
            if not np.all(np.isfinite(c)):
                continue
            self.vistos[lado] += 1
            self.lados_px.append(float(np.linalg.norm(c[0] - c[1])))
            self.w_det.writerow([f"{t:.3f}", f"{stamp:.6f}", lado, int(i), g["fase"], g["paso"], g.get("bloque", ""),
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
        """Primera línea que es un error (se mira ANTES: "HOMING_ERROR" empieza con "HOMING") o que empieza con algo
        de `buenos`. (línea, ok) o (None, False) si vence."""
        fin = time.time() + timeout
        while time.time() < fin:
            self.io.girar(0.05)
            while self.resp:
                l = self.resp.pop(0)
                if l.startswith(ERRORES) or any(e in l for e in ERRORES_EN) or ERROR_RE.match(l):
                    return l, False
                if l.startswith(buenos):
                    return l, True
        return None, False

    def estado_nuevo(self, despues_de, timeout=2.0):
        """Espera un /brazo/estado recibido después de `despues_de`; si no llega, Abortar."""
        fin = time.time() + timeout
        while self.t_estado <= despues_de and time.time() < fin:
            self.io.girar(0.05)
        if self.t_estado <= despues_de:
            raise Abortar(f"sin /brazo/estado nuevo en {timeout:.0f} s")

    def revisar_publicadores(self):
        if hasattr(self.io, "otros_publicadores") and self.io.otros_publicadores() > 0 and not self.args.forzar:
            raise Abortar("hay otro nodo publicando en /brazo/comando (¿el puente de la app?)")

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
            raise Abortar("sin imágenes de ninguna cámara: ¿la visión está prendida? (--img)")
        if dv["left"] + dv["right"] == 0:
            self.sin_ver += 1
            self.log(f"   aviso: no se vio el ID {self.args.id} ({self.sin_ver} capturas seguidas)")
            if self.sin_ver >= self.args.max_sin_ver:
                raise Abortar(f"{self.sin_ver} capturas seguidas sin ver el marcador (mirar fotos/)")
        else:
            self.sin_ver = 0
        return dv["left"] + dv["right"]

    def llego_valido(self, l, o):
        """'LLEGO,t,q1,q2,q3,e1,e2,e3' -> (q, e) si corresponde al mv a o; si no, Abortar."""
        v = l.split(",")
        try:
            nums = [float(x) for x in v[1:8]]
        except ValueError:
            nums = []
        if len(v) != 8 or len(nums) != 7 or not all(map(math.isfinite, nums)):
            raise Abortar(f"LLEGO mal formado: {l}")
        q, e = nums[1:4], nums[4:7]
        dif = max(abs(qi + ei - oi) for qi, ei, oi in zip(q, e, o))
        if dif > 0.02:
            raise Abortar(f"LLEGO de otro movimiento (q + e difiere {dif:.2f}° del objetivo {list(o)}): {l}")
        if max(abs(x) for x in e) > E_MAX_LLEGO:
            raise Abortar(f"LLEGO con error grande ({e}°): {l}")
        return q, e

    def ir(self, i, paso):
        """Los mv del paso, esperando cada LLEGO válido. Devuelve True si llegó; Abortar si no."""
        grabar = paso.get("captura") == "mov"
        for j, o in enumerate(paso["mv"]):
            o = [float(v) for v in o]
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
                    q, e = self.llego_valido(l, o)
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
                raise Abortar(f"paso {i} ({paso.get('etiqueta', '')}): {l or f'sin LLEGO en {self.args.timeout:.0f} s'}")
        return True

    def homing(self, i, p):
        t_cmd = time.time()
        self.mandar("h")
        l, bien = self.esperar(("HOMING,",), self.args.timeout_homing)
        if not bien:
            raise Abortar(f"homing (paso {i}): {l or 'no terminó a tiempo'}")
        self.log(f"   {l}")
        self.io.girar(0.5)
        self.estado_nuevo(max(t_cmd, time.time() - 0.05))
        self.esperar_quieto(5.0, "después de 'h'")
        pose = self.k.HOMING_POSE
        tol = self.k.CFG["HOMING_TOL_SIN_FIRME"] + 0.5
        if self.c != "111":
            raise Abortar(f"después de 'h' los ceros son {self.c}")
        if max(abs(a - b) for a, b in zip(self.q, pose)) > tol:
            raise Abortar(f"después de 'h' el brazo está en {self.q}, no en {list(pose)} (± {tol:.1f}°)")

    def esperar_quieto(self, timeout, cuando):
        """Las tres quietas (e en QUIETA: llegó, firme o frenada) en un estado nuevo; si no, Abortar."""
        fin = time.time() + timeout
        while True:
            t = time.time()
            self.estado_nuevo(t - 0.05)
            if all(e in QUIETA for e in self.e):
                return
            if t > fin:
                raise Abortar(f"{cuando}: alguna articulación no está quieta (e = {self.e}; 1 = yendo, 0 = suelta)")
            self.io.girar(0.1)

    def preparar(self):
        """Confirma vel y muñeca antes del primer movimiento (si no, Abortar sin haber movido nada)."""
        a = self.args
        self.mandar(f"vel {a.vel:.2f}")
        l, ok = self.esperar((">> mv a ",), 3.0)
        if not ok or abs(float(re.search(r">> mv a (-?[\d.]+)", l).group(1)) - a.vel) > 0.006:
            raise Abortar(f"el firmware no confirmó 'vel {a.vel:.2f}': {l}")
        self.vel_cambiada = abs(a.vel - 1.0) > 1e-6
        if a.muneca_cero:
            self.mandar("mn 0")
            l, ok = self.esperar(("SERVO_LLEGO,muneca,",), 8.0)
            if not ok or not l.endswith(",1500"):
                raise Abortar(f"la muñeca no confirmó 'mn 0' (SERVO_LLEGO,muneca,1500): {l}")

    def detener(self, motivo):
        """Corte: "s" tres veces, antes de cerrar nada, y CONFIRMAR con un estado nuevo que ninguna sigue moviéndose
        (pedida no es lo mismo que confirmada: si no se confirma, avisar que hay que usar la seta)."""
        enviados = 0
        t0 = time.time()
        for _ in range(3):
            try:
                self.mandar("s")
                enviados += 1
                self.io.girar(0.1)
            except BaseException as ex:   # noqa: BLE001 (seguir intentando)
                print(f"  (no pude mandar 's': {ex})", flush=True)
        confirmada = False
        if enviados:
            try:
                fin = time.time() + 3.0
                while time.time() < fin and not confirmada:
                    self.io.girar(0.1)
                    confirmada = self.t_estado > t0 + 0.2 and self.e is not None and not any(e in (5, 6) for e in self.e)
            except BaseException as ex:   # noqa: BLE001
                print(f"  (no pude leer el estado: {ex})", flush=True)
        if confirmada:
            self.log(f"CORTE: {motivo}. Parada CONFIRMADA: ninguna articulación siguiendo ni en homing (e = {self.e}).")
        else:
            self.log(f"CORTE: {motivo}. ¡Parada NO CONFIRMADA ('s' mandado {enviados}/3; ningún estado nuevo "
                     f"muestra el brazo quieto)! Mirar el brazo y usar la SETA si se sigue moviendo.")
        self.parada_confirmada = confirmada

    # ---- la prueba
    def correr(self):
        a, pasos = self.args, self.plan["pasos"]
        sys.path.insert(0, str(AQUI))
        import cinematica95 as k
        self.k = k
        self.sin_ver = 0
        self.vel_cambiada = False
        self.parada_confirmada = None
        mal = validar_plan(self.plan, k)
        if mal:
            raise SystemExit("el plan no pasa la validación (no se movió nada):\n  " + "\n  ".join(mal[:20]))
        reposo = self.plan["meta"]["reposo"]
        # estado de partida de cada paso (el último mv del paso anterior)
        inicio = [None] * len(pasos)
        s = None
        for n, p in enumerate(pasos):
            inicio[n] = s
            if p["tipo"] == "mv":
                s = p["mv"][-1]
            elif p["tipo"] == "inicio":
                s = p["q"]
            else:
                s = None
        if not 0 <= a.desde < len(pasos):
            raise SystemExit(f"--desde {a.desde} fuera del plan (0 a {len(pasos) - 1})")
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
        def chequear_inicio():
            """El brazo como lo pide el paso --desde (se revisa antes y DESPUÉS del Enter, con un estado nuevo)."""
            self.estado_nuevo(time.time() - 0.05)
            if pasos[a.desde]["tipo"] == "cmd" and a.desde == 0:
                # homing inicial: puede no tener ceros; quieto (o suelto) y con J2 baja si ya tiene cero
                if any(e in (5, 6) for e in self.e):
                    raise SystemExit(f"el brazo se está moviendo (e = {self.e}): esperar o mandar 's'")
                if self.c[1:] == "11" and self.q[1] > k.CFG["HOMING_Q2_MAX_ARRANQUE"] - 1:
                    raise SystemExit(f"el plan empieza con 'h' y J2 está en {self.q[1]:.1f}°: bajarla antes")
                return
            # cualquier otro arranque (también --desde en un paso de homing): quieto en el reposo con ceros
            s0 = pasos[a.desde]["q"] if pasos[a.desde]["tipo"] == "inicio" else inicio[a.desde]
            if s0 is None or max(abs(x - y) for x, y in zip(s0, reposo)) > 0.5:
                validos = [n for n in range(len(pasos)) if inicio[n] and pasos[n]["tipo"] in ("mv", "cmd")
                           and max(abs(x - y) for x, y in zip(inicio[n], reposo)) <= 0.5]
                cerca = min(validos, key=lambda n: abs(n - a.desde)) if validos else None
                raise SystemExit(f"el paso {a.desde} no arranca desde el reposo: usar uno que sí (el más cercano: {cerca})")
            if (self.c != "111" or max(abs(x - y) for x, y in zip(self.q, reposo)) > 3
                    or not all(e in QUIETA for e in self.e)):
                raise SystemExit(f"el brazo tiene que estar QUIETO (e 2, 3 o 4) en el reposo {reposo} con ceros: {self.estado}")

        chequear_inicio()
        if not a.si:
            input(f"{len(pasos) - a.desde} pasos (~{self.plan['meta'].get('t_estimado_min', '?')} min). Área libre, seta a "
                  f"mano. Enter para empezar (Ctrl+C para salir) ")
            chequear_inicio()   # el brazo pudo moverse mientras se esperaba el Enter
        t0 = time.time()
        ok = False
        try:
            self.revisar_publicadores()
            self.preparar()
            for i in range(a.desde, len(pasos)):
                p = pasos[i]
                print(f"== [{i}/{len(pasos) - 1}] {p.get('etiqueta', '')}  ({(time.time() - t0) / 60:.1f} min)", flush=True)
                self.revisar_publicadores()
                if p["tipo"] == "inicio":
                    continue
                if p["tipo"] == "cmd":
                    self.homing(i, p)
                    continue
                self.ir(i, p)
                if p.get("captura") == "quieto":
                    self.capturar(p, i, "quieto")
                elif p.get("captura") == "ruido":
                    self.capturar(p, i, "ruido", segundos=p.get("segundos", 10.0))
                self.flush()
            ok = True
        except Abortar as ex:
            self.detener(str(ex))
        except BaseException as ex:   # Ctrl+C, SIGTERM (ver main), errores de Python: igual se manda "s"
            self.detener(f"{type(ex).__name__}: {ex}")
            if not isinstance(ex, (KeyboardInterrupt, SystemExit)):
                import traceback
                traceback.print_exc()
        finally:
            if ok and self.vel_cambiada:
                self.mandar("vel 1")
                self.io.girar(0.3)
            elif self.vel_cambiada:
                self.log(f"ojo: la placa quedó con 'vel {a.vel:.2f}' (mandar 'vel 1' o reiniciar antes de la cosecha)")
            self.flush()
        self.log(f"{'TERMINADA' if ok else 'CORTADA'} en {(time.time() - t0) / 60:.1f} min. Datos en {self.out}")
        return ok

    def cerrar(self):
        meta = {"args": vars(self.args), "camera_info": self.info, "inicio": self.t_inicio,
                "fin": time.strftime("%Y-%m-%d %H:%M:%S"), "imagenes_descartadas": self.err_img}
        (self.out / "meta.json").write_text(json.dumps(meta, indent=1, default=str))
        for f in (self.f_est, self.f_ev, self.f_det, self.f_ll):
            f.close()


def vel_valida(v):
    f = float(v)
    if not 0.2 <= f <= 1.0:
        raise argparse.ArgumentTypeError("vel entre 0.2 y 1.0 (lo que acepta el firmware)")
    return f


def no_negativo(v):
    n = int(v)
    if n < 0:
        raise argparse.ArgumentTypeError("tiene que ser >= 0")
    return n


def _sigterm(*_):
    raise KeyboardInterrupt("SIGTERM")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("plan")
    ap.add_argument("--salida", default="~/pruebas_30", help="carpeta base (def. ~/pruebas_30)")
    ap.add_argument("--desde", type=int, default=0, help="seguir desde este paso (tiene que arrancar en el reposo)")
    ap.add_argument("--vel", type=vel_valida, default=1.0, help="factor de velocidad de los mv, 0.2-1.0 (def. 1)")
    ap.add_argument("--frames", type=int, default=10, help="imágenes de cada cámara por captura quieto (def. 10)")
    ap.add_argument("--espera", type=float, default=1.0, help="s quieto después del LLEGO antes de las fotos (def. 1)")
    ap.add_argument("--max-captura-s", type=float, default=4.0)
    ap.add_argument("--timeout", type=float, default=60.0, help="s máximos por mv (def. 60)")
    ap.add_argument("--timeout-homing", type=float, default=240.0)
    ap.add_argument("--reintentos", type=no_negativo, default=0,
                    help="reintentos de un mv cortado SOLO por 'no quedan firmes' (def. 0: ninguno)")
    ap.add_argument("--max-sin-ver", type=int, default=3, help="capturas seguidas sin ver el marcador antes de cortar (def. 3)")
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
    signal.signal(signal.SIGTERM, _sigterm)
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
