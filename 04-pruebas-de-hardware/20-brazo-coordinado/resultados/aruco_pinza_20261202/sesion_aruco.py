"""Sesión de fotos del ArUco de la pinza (2/12). Corre en la Pi con el puente PARADO (la visión prendida).
Por cada paso de pasos_aruco.json manda los mv por /brazo/comando (a media velocidad), espera la llegada (|q - o| < 0,6°
y las tres firmes) y, en las poses con foto, espera 1,5 s quieto y guarda la imagen de las dos cámaras, el estado del brazo
y los ArUco detectados en ~/fotos_aruco/sesion_<fecha>/ (poses.csv). Cualquier corte o rechazo del firmware: "s" y termina.
Uso: python3 sesion_aruco.py pasos_aruco.json [--desde N]"""
import sys, os, time, json, re, csv
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Image

ANG = re.compile(r'q=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+);e=(\d),(\d),(\d);c=(\d+)')
CORTE = ('CORTAD', 'rechaz', 'ERROR', 'no se puede', 'sale de la franja', 'Fuera de rango', 'Bajarla')

def bgr(m):
    a = np.frombuffer(m.data, np.uint8)
    if m.encoding in ('bgra8', 'rgba8'):
        img = a.reshape(m.height, m.step // 4, 4)[:, :m.width]
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR if m.encoding == 'bgra8' else cv2.COLOR_RGBA2BGR)
    img = a.reshape(m.height, m.step // 3, 3)[:, :m.width]
    return img if m.encoding == 'bgr8' else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

class Sesion(Node):
    def __init__(self):
        super().__init__('sesion_aruco')
        self.pub = self.create_publisher(String, '/brazo/comando', 1)
        self.estado, self.resp, self.img = None, [], {}
        self.create_subscription(String, '/brazo/estado', lambda m: setattr(self, 'estado', m.data), 10)
        self.create_subscription(String, '/brazo/respuesta', lambda m: self.resp.append(m.data), 50)
        for lado in ('left', 'right'):
            self.create_subscription(Image, f'/{lado}/image_raw', lambda m, l=lado: self.img.__setitem__(l, (time.time(), m)),
                                     qos_profile_sensor_data)
    def mandar(self, t):
        self.pub.publish(String(data=t)); print('  <<', t, flush=True)
    def girar(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=.05)
    def q(self):
        m = ANG.search(self.estado or '')
        return None if m is None else ([float(m.group(i)) for i in (1, 2, 3)], [m.group(i) for i in (4, 5, 6)], m.group(7))
    def ir(self, o, timeout=60.):
        self.resp.clear()
        self.mandar('mv ' + ' '.join(f'{v:.2f}' for v in o))
        end = time.time() + timeout
        while time.time() < end:
            self.girar(.1)
            for r in self.resp:
                if 'CORTADO' in r or 'MV_ERROR' in r or 'rechaz' in r.lower() or 'no se puede' in r.lower():
                    raise RuntimeError(r)
                if 'Llegó' in r:
                    print('  >>', r, flush=True)
                    return
            self.resp.clear()
        raise RuntimeError(f'no llegó a {o} en {timeout:.0f} s (estado {self.estado})')

def main():
    pasos = json.load(open(sys.argv[1]))
    desde = int(sys.argv[sys.argv.index('--desde') + 1]) if '--desde' in sys.argv else 1
    rclpy.init(); n = Sesion()
    out = os.path.expanduser(time.strftime('~/fotos_aruco/sesion_%Y%m%d_%H%M%S')); os.makedirs(out)
    import shutil; shutil.copy(os.path.expanduser('~/fotos_aruco/medidas_marcador.json'), out)
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    end = time.time() + 10
    while n.estado is None and time.time() < end:
        n.girar(.2)
    st = n.q()
    if st is None or st[2] != '111':
        raise SystemExit(f'brazo sin estado o sin ceros: {n.estado}')
    if abs(st[0][1] - 17) > 3 or abs(st[0][2] - 4) > 3:
        raise SystemExit(f'el brazo no está en reposo (3, 17, 4): {st[0]}')
    f = open(f'{out}/poses.csv', 'w', newline=''); w = csv.writer(f)
    w.writerow(['pose', 'r_mm', 'ang', 'z_modelo', 'q1_ped', 'q2_ped', 'q3_ped', 'q1', 'q2', 'q3', 'lado', 'id', 'esquinas_px'])
    n.mandar('vel 0.5 4 0.5'); n.girar(.3)
    try:
        for paso in pasos:
            foto = paso.get('foto')
            if foto and int(foto[1:3]) < desde:
                for o in paso['mv']:
                    pass
            print(f"== {foto or 'recoger / girar J1'}", flush=True)
            for o in paso['mv']:
                n.ir(o)
            if not foto or int(foto[1:3]) < desde:
                continue
            n.girar(1.5)
            t0 = time.time()
            while time.time() - t0 < 5 and not all(n.img.get(l, (0,))[0] > t0 for l in ('left', 'right')):
                n.girar(.05)
            q = n.q()[0]
            vistos = []
            for lado in ('left', 'right'):
                if lado not in n.img:
                    continue
                im = bgr(n.img[lado][1]); nombre = f"{foto.split()[0]}_{lado}.png"
                cv2.imwrite(f'{out}/{nombre}', im)
                c, ids, _ = cv2.aruco.detectMarkers(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), dic)
                for i, cc in zip([] if ids is None else ids.ravel(), [] if ids is None else c):
                    w.writerow([foto.split()[0], paso['r'], paso['ang'], paso['z'], *paso['q'], *q, lado, int(i),
                                json.dumps(np.round(cc[0], 2).tolist())])
                    vistos.append(f'{lado} id{int(i)} {np.linalg.norm(cc[0][0] - cc[0][1]):.0f}px')
                if ids is None:
                    w.writerow([foto.split()[0], paso['r'], paso['ang'], paso['z'], *paso['q'], *q, lado, '', ''])
            f.flush()
            print(f"   FOTO {foto}: q {q} | ArUco: {', '.join(vistos) or 'NINGUNO'}", flush=True)
    except (RuntimeError, KeyboardInterrupt) as e:
        n.mandar('s'); print('CORTADO:', e, flush=True)
    finally:
        n.mandar('vel 1 4 0.5'); n.girar(.3)
        f.close(); print('guardado en', out, flush=True)
        n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
