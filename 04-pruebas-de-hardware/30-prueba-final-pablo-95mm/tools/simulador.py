#!/usr/bin/env python3
"""30 (95 mm): brazo y cámaras SIMULADOS para probar correr_prueba.py y analizar_prueba.py sin el robot (--simular).

El brazo va a cada mv en ~0,6 s, llega con un error aleatorio chico por articulación (más un sesgo fijo por pose, como
el real) y responde LLEGO / HOMING como el firmware. Las cámaras dibujan el ArUco ID 11 donde lo pone la cinemática de
cinematica95.py (muñeca + un desplazamiento "verdadero" conocido) visto con la calibración cámara-brazo del 12/11, con ruido de
píxel. El análisis tiene que devolver ese desplazamiento y repetibilidades del orden de lo simulado.
"""
import sys
import time

import cv2
import numpy as np

OFF_VERDAD = np.array([50.0, -110.0, 45.0])   # mm, marco de la herramienta (a lo largo, izquierda, arriba)
LADO = 33.6
SIGMA_Q = 0.05           # ° de ruido por llegada
SIGMA_PX = 0.15          # px de ruido de las esquinas
F, CX, CY, B = 672.126, 425.456, 236.810, 0.1003   # como left.yaml / right.yaml del 2/12 (rectificadas)


class Msg:
    def __init__(self, gris, t):
        self.gris, self.t = gris, t


class IoSimulado:
    def __init__(self, prueba, plan):
        import json
        from pathlib import Path
        aqui = Path(__file__).absolute().parent
        sys.path.insert(0, str(aqui))
        import cinematica95 as k
        self.k = k
        c = json.loads((aqui / "calib_camara_brazo.json").read_text())
        self.R, self.t = np.array(c["R"]), np.array(c["t_mm"])
        self.pr = prueba
        self.q = np.array(plan["meta"]["reposo"], float) + [0.0, -11.0, 0.0]   # abajo, sin cero
        self.ceros = "000"
        self.mov = None            # (t0, q0, q1, dur, respuesta)
        self.pend = []             # (t, texto)
        self.t_est = self.t_img = 0.0
        self.rng = np.random.default_rng(1)
        self.sesgo = {}
        P = np.array([[F, 0, CX, 0], [0, F, CY, 0], [0, 0, 1, 0]], float)
        Pr = P.copy()
        Pr[0, 3] = -F * B
        for lado, PP in (("left", P), ("right", Pr)):
            prueba.al_info(lado, {"width": 640, "height": 480, "K": list(P[:, :3].ravel()), "D": [0.0] * 5,
                                  "R": list(np.eye(3).ravel()), "P": list(PP.ravel()), "distortion_model": "plumb_bob"})
        self.P = {"left": P, "right": Pr}
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        m = (cv2.aruco.generateImageMarker(d, 11, 120) if hasattr(cv2.aruco, "generateImageMarker")
             else cv2.aruco.drawMarker(d, 11, 120))
        self.marca = cv2.copyMakeBorder(m, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)

    def gris(self, m):
        return m.gris

    def otros_publicadores(self):
        return 0

    def publicar(self, texto):
        t = time.time()
        c = texto.split()
        if c[0] == "mv":
            o = np.array([float(v) for v in c[1:4]])
            clave = tuple(np.round(o, 1))
            if clave not in self.sesgo:
                self.sesgo[clave] = self.rng.normal(0, 0.04, 3)
            fin = o + self.sesgo[clave] + self.rng.normal(0, SIGMA_Q, 3)
            dur = 0.3 + 0.01 * float(np.max(np.abs(o - self.q)))
            if self.pr.grabando:   # filmando (bloque T): más lento, como el real (5-15 s), para tener imágenes
                dur = 1.0 + 0.25 * float(np.max(np.abs(o - self.q)))
            self.mov = (t, self.q.copy(), fin, dur, o)
        elif c[0] == "h":
            if self.ceros != "111":   # el aviso real del firmware en un homing normal (no es un error)
                self.pend.append((t + 0.05, ">> Alguna sin cero: bajan juntas despacio hasta sus finales de carrera, "
                                            "desde donde estén (mano cerca)."))
            self.mov = (t, self.q.copy(), np.array([3.0, 6.0, 3.0]), 1.0, None)
        elif c[0] == "mn":   # como servos.cpp: SERVO_VA y SERVO_LLEGO con el NOMBRE del servo
            self.pend.append((t + 0.05, "SERVO_VA,muneca,1500"))
            self.pend.append((t + 0.2, "SERVO_LLEGO,muneca,1500"))
        elif c[0] == "vel":
            f = float(c[1])
            self.pend.append((t + 0.05, f">> mv a {f:.2f} de vMax/aMax (J2/J3 {20 * f:.0f} °/s, J1 {30 * f:.0f} °/s); "
                                        "aproximación de J2/J3 a 4.0 °/s; asentamiento 0.5 s. Se pierde al reiniciar"))
        elif c[0] == "s":
            self.mov = None

    def _paso(self, t):
        if self.mov:
            t0, q0, q1, dur, o = self.mov
            s = min(1.0, (t - t0) / dur)
            s = s * s * (3 - 2 * s)
            self.q = q0 + s * (q1 - q0)
            if t - t0 >= dur:
                self.mov = None
                if o is None:
                    self.ceros = "111"
                    self.pend.append((t + 0.1, f"HOMING,{int(t * 1000)},0.000,0.008,0.008,111"))
                else:
                    e = o - self.q
                    self.pend.append((t + 0.2, f">> Llegó: ...\nLLEGO,{int(t * 1000)}," + ",".join(f"{v:.3f}" for v in self.q)
                                      + "," + ",".join(f"{v:.3f}" for v in e)))
        for tt, texto in list(self.pend):
            if t >= tt:
                self.pend.remove((tt, texto))
                self.pr.al_resp(texto, t)
        if t - self.t_est >= 0.1:
            self.t_est = t
            # como estadoTele(): 3 firme, 5 siguiendo (mv), 6 homing
            est = 3 if self.mov is None else (6 if self.mov[4] is None else 5)
            self.pr.al_estado(f"q={self.q[0]:.2f},{self.q[1]:.2f},{self.q[2]:.2f};e={est},{est},{est};c={self.ceros};fc=000;", t)
        if t - self.t_img >= 0.1:
            self.t_img = t
            for lado in ("left", "right"):
                st = t + (0.004 if lado == "right" else 0.0)   # stamps de las dos cámaras apenas distintos
                self.pr.al_imagen(lado, Msg(self._imagen(lado) if self.pr.grabando else None, st), st, t)

    def _imagen(self, lado):
        q1, q2, q3 = self.q
        tip, pts = self.k.directa(q1, q2, q3)
        mun = np.array(pts[2])
        u = np.array(tip)[:2] - np.array(pts[0])[:2]
        u = np.r_[u / np.linalg.norm(u), 0]
        v = np.cross([0, 0, 1], u)
        M = np.column_stack([u, v, [0, 0, 1]])
        c = mun + M @ OFF_VERDAD
        # esquinas: marcador con la normal hacia -v (lado derecho), "arriba" = z; orden ArUco: sup-izq, sup-der, inf-der, inf-izq
        xm, ym = u, np.array([0, 0, 1.0])
        h = LADO / 2
        esq = [c + (-h) * xm + h * ym, c + h * xm + h * ym, c + h * xm - h * ym, c + (-h) * xm - h * ym]
        inv_cin = lambda w: np.array([w[1], -w[0], w[2]])        # marco de cinematica -> brazo_base
        px = []
        for e in esq:
            pc = self.R.T @ (inv_cin(e) - self.t)                # brazo_base -> cámara (mm)
            if pc[2] <= 50:
                return np.full((480, 640), 128, np.uint8)
            x = self.P[lado] @ np.r_[pc / 1000.0, 1.0]
            px.append(x[:2] / x[2] + self.rng.normal(0, SIGMA_PX, 2))
        px = np.array(px, np.float32)
        n = self.marca.shape[0]
        src = np.array([[30, 30], [n - 30, 30], [n - 30, n - 30], [30, n - 30]], np.float32)
        H = cv2.getPerspectiveTransform(src, px)
        img = cv2.warpPerspective(self.marca, H, (640, 480), flags=cv2.INTER_LINEAR, borderValue=128)
        return img

    def girar(self, s):
        fin = time.time() + s
        while True:
            self._paso(time.time())
            if time.time() >= fin:
                break
            time.sleep(0.01)
