"""Calibración del ArUco de la pinza contra el agarre (2/12). Corre en la Pi con el puente andando (solo escucha).
  limon : mide el limón 6 s (/limon/todos, el más visto; brazo en reposo, fuera de la vista) y lo guarda.
  pinza : con la pinza centrada a mano en ese limón (abierta, como para cerrar), mide el ArUco 11 (estéreo si lo ven
          las dos cámaras; si no, PnP en la derecha) y anota dónde queda el centro del limón respecto del marcador, en
          el marco de la herramienta (adelante = radial desde J1, izquierda, arriba; mm del modelo, como el agarre).
  ver   : las muestras y su promedio.
Todo en ~/fotos_aruco/calib_pinza.json (y las imágenes)."""
import sys, os, json, time
import numpy as np, cv2, yaml
sys.path.insert(0, os.path.expanduser('~/scripts/20-brazo-coordinado/tools'))
sys_argv, sys.argv = sys.argv, sys.argv[:1]
import punta as p, ajuste_camara as ajc, cinematica as k

DIR = os.path.expanduser('~/fotos_aruco'); ARCH = f'{DIR}/calib_pinza.json'
LADO, ID = 33.6, 11
CAL = os.path.expanduser('~/vision_estereo/config/calibracion_mastil')

def cargar():
    return json.load(open(ARCH)) if os.path.exists(ARCH) else {'muestras': []}

def a_pipeline(cam_mm, radio):
    R, t, _, _ = ajc.cargar_tf(p.CAL_CAMARA, p.CAL_BRAZO, p.RADIO_LIMON, p.CAL_SIN)
    x, y, z = ajc.camara_a_cinematica(R, t, np.asarray(cam_mm, float), radio)
    return np.array([float(x), float(y), p.Z_VISION_A + p.Z_VISION_B * float(z)])

def marco(q1q2q3):
    pts = k.directa(*q1q2q3)[1]
    u = np.array(pts[-1][:2]) - np.array(pts[0][:2]); u = np.r_[u / np.linalg.norm(u), 0.]
    return np.column_stack([u, np.cross([0, 0, 1.], u), [0, 0, 1.]])   # columnas: adelante, izquierda, arriba

def marcador():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    rclpy.init(); n = rclpy.create_node('calib_pinza'); img, est = {}, [None]
    for lado in ('left', 'right'):
        n.create_subscription(Image, f'/{lado}/image_raw', lambda m, l=lado: img.__setitem__(l, m), qos_profile_sensor_data)
    n.create_subscription(String, '/brazo/estado', lambda m: est.__setitem__(0, m.data), 10)
    fin = time.time() + 15
    while time.time() < fin and (len(img) < 2 or est[0] is None):
        rclpy.spin_once(n, timeout_sec=.1)
    n.destroy_node(); rclpy.shutdown()
    if est[0] is None:
        raise SystemExit('sin /brazo/estado')
    q = [float(v) for v in est[0].split('q=')[1].split(';')[0].split(',')]
    cal = {s: yaml.safe_load(open(f'{CAL}/{s}.yaml')) for s in ('left', 'right')}
    K = {s: np.array(cal[s]['camera_matrix']['data']).reshape(3, 3) for s in cal}
    D = {s: np.array(cal[s]['distortion_coefficients']['data']) for s in cal}
    Rr = {s: np.array(cal[s]['rectification_matrix']['data']).reshape(3, 3) for s in cal}
    P = {s: np.array(cal[s]['projection_matrix']['data']).reshape(3, 4) for s in cal}
    B = -P['right'][0, 3] / P['right'][0, 0] * 1000; KR = P['left'][:, :3]
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    esq, stamp = {}, time.strftime('%Y%m%d_%H%M%S')
    for lado, m in img.items():
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // 4, 4)[:, :m.width]
        bgr = cv2.cvtColor(a, cv2.COLOR_BGRA2BGR); cv2.imwrite(f'{DIR}/calib_{stamp}_{lado}.png', bgr)
        c, ids, _ = cv2.aruco.detectMarkers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), dic)
        for i, cc in zip([] if ids is None else ids.ravel(), [] if ids is None else c):
            if i == ID:
                esq[lado] = cv2.undistortPoints(cc.reshape(-1, 1, 2), K[lado], D[lado], R=Rr[lado], P=P[lado]).reshape(-1, 2)
    if 'right' not in esq:
        raise SystemExit(f'la cámara derecha no ve el ArUco {ID} (vistas: {list(esq)}): ¿lo tapa algo?')
    if 'left' in esq:
        disp = esq['left'][:, 0] - esq['right'][:, 0]; z = P['left'][0, 0] * B / disp
        cam = np.column_stack([(esq['left'][:, 0] - KR[0, 2]) * z / KR[0, 0], (esq['left'][:, 1] - KR[1, 2]) * z / KR[1, 1], z]).mean(0)
        como = 'estéreo'
    else:   # PnP en la derecha, llevado a la escala del estéreo (2/12: el estéreo da 4 % más lejos que el tamaño real)
        obj = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], float) * LADO / 2
        _, _, tv = cv2.solvePnP(obj, esq['right'], KR, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        cam = (tv.ravel() + [B, 0, 0]) * 35.0 / LADO; como = 'PnP derecha'
    return cam, q, como

def main():
    modo = sys_argv[1] if len(sys_argv) > 1 else 'ver'
    d = cargar()
    if modo == 'limon':
        v = p.Vision(); grupos, _ = v.medir_todos(6.0)
        if not grupos:
            raise SystemExit('no veo limones (¿visión prendida? ¿brazo fuera de la vista?)')
        cara, nn, disp = grupos[0]
        d['limon'] = {'cara': [float(x) for x in cara], 'n': nn, 'disp': disp, 'hora': time.strftime('%H:%M:%S')}
        L = a_pipeline(cara, p.RADIO_LIMON)
        print(f'limón: {nn} posiciones, dispersión {disp:.1f} mm; a {np.hypot(*L[:2]) / 10:.0f} cm de J1, '
              f'~{(256 + 1.43 * L[2]) / 10:.0f} cm del piso')
    elif modo == 'pinza':
        cam, q, como = marcador()
        d['pinza'] = {'q': q, 'marcador_cam': [float(x) for x in cam], 'como': como}
        M = a_pipeline(cam, 0.)
        print(f'ArUco ({como}) con q {q}: a {np.hypot(*M[:2]) / 10:.0f} cm de J1, ~{(256 + 1.43 * M[2]) / 10:.0f} cm del piso')
    if d.get('pinza') and d.get('limon'):   # las dos mediciones (en cualquier orden): una muestra
        pz = d.pop('pinza'); li = d.pop('limon')
        M = a_pipeline(pz['marcador_cam'], 0.); L = a_pipeline(li['cara'], p.RADIO_LIMON)
        off = marco(pz['q']).T @ (L - M)
        d['muestras'].append({**pz, 'limon': li, 'offset': [round(float(x), 1) for x in off]})
        print(f'muestra {len(d["muestras"])}: el limón respecto del ArUco: adelante {off[0]:+.0f}, '
              f'izquierda {off[1]:+.0f}, arriba {off[2]:+.0f} mm')
    if d['muestras']:
        o = np.array([m['offset'] for m in d['muestras']])
        print(f'{len(o)} muestras: promedio {np.round(o.mean(0), 0)} ± {np.round(o.std(0), 0)} mm (adelante, izq, arriba)')
    json.dump(d, open(ARCH, 'w'), indent=1)

main()
