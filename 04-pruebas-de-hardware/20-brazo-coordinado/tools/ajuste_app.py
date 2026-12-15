"""Ajuste fino con la app (2/12), sin flashear el firmware serie: el usuario centra la pinza en el limón con el joystick
y se guarda lo mismo que guardaba "ajustar" de punta.py (limón medido sin ajuste fino y punta real por los encoders).
  pinza : guarda los ángulos del brazo (la pinza centrada en el limón)
  limon : mide el limón (con el brazo fuera de la vista)          -> en cualquier orden; con los dos, un punto
  fin   : ajusta solo con los puntos de este archivo (no toca ajuste_agarre.json: lo deja en /tmp para comparar)
CSV: ~/scripts/20-brazo-coordinado/resultados/ajuste_20261202.csv (mismo formato; "ajuste fin" de punta.py no lo lee)"""
import json, math, os, sys, time, tempfile, pathlib
modo = sys.argv[1] if len(sys.argv) > 1 else 'ver'
sys.argv = sys.argv[:1]
sys.path.insert(0, os.path.expanduser('~/scripts/20-brazo-coordinado/tools'))
import numpy as np
import punta as p, cinematica as k
CSV = p.RES / 'ajuste_20261202.csv'
PEND = os.path.expanduser('~/fotos_aruco/ajuste_app_pendiente.json')
CAB = 'hora,bx,by,bz,mx,my,mz,cara_x,cara_y,cara_z,h_mm,adelante_mm,izquierda_mm,arriba_mm\n'
d = json.load(open(PEND)) if os.path.exists(PEND) else {}

if modo == 'pinza':
    import rclpy
    from std_msgs.msg import String
    rclpy.init(); n = rclpy.create_node('ajuste_app'); est = [None]
    n.create_subscription(String, '/brazo/estado', lambda m: est.__setitem__(0, m.data), 10)
    fin = time.time() + 10
    while time.time() < fin and est[0] is None:
        rclpy.spin_once(n, timeout_sec=.1)
    if est[0] is None:
        sys.exit('sin /brazo/estado')
    d['q'] = [float(v) for v in est[0].split('q=')[1].split(';')[0].split(',')]
    print(f'pinza: q {d["q"]} (punta a {math.hypot(*k.directa(*d["q"])[0][:2]) / 10:.0f} cm de J1)')
elif modo == 'limon':
    grupos, _ = p.Vision().medir_todos(6.0)
    if not grupos:
        sys.exit('no veo limones (¿visión prendida? ¿brazo fuera de la vista?)')
    cara, nn, disp = grupos[0]
    d['limon'] = [[float(x) for x in cara], nn, float(disp)]
    print(f'limón: {nn} posiciones, dispersión {disp:.1f} mm' + (f' ({len(grupos)} limones: tomo el primero)' if len(grupos) > 1 else ''))
elif modo == 'fin':
    with tempfile.TemporaryDirectory() as t:
        (pathlib.Path(t) / 'ajuste_20261202.csv').write_text(CSV.read_text())
        p.RES, p.AJUSTE_JSON = pathlib.Path(t), pathlib.Path('/tmp/ajuste_agarre_app.json')
        p.ajuste_fin()
    print(open('/tmp/ajuste_agarre_app.json').read())

if 'q' in d and 'limon' in d:
    tf = p.cargar_tf_agarre(); p.cargar_ajuste()
    cara, nn, disp = d['limon']
    pedido = np.array(p.limon_de_cara(tf, cara, nn, disp, usar_ajuste=True), float)   # lo que pide hoy el puente
    base, h = np.array(p.ULTIMA['base']), p.ULTIMA['h']
    meta = np.array(k.directa(*d['q'])[0])
    r = math.hypot(*base[:2]); u = np.array([base[0] / r, base[1] / r, 0]); izq = np.array([-u[1], u[0], 0])
    dd, dp = meta - base, meta - pedido
    fila = (time.strftime('%H:%M:%S'), *[round(v, 1) for v in base], *[round(v, 1) for v in meta],
            *[round(v, 1) for v in cara], round(h, 1), round(float(dd @ u), 1), round(float(dd @ izq), 1),
            round(float(dd[2]) * 1.43, 1))
    nuevo = not CSV.exists()
    with open(CSV, 'a') as f:
        f.write(CAB if nuevo else '')
        f.write(','.join(map(str, fila)) + '\n')
    n = len(CSV.read_text().splitlines()) - 1
    print(f'punto {n}: limón a {r / 10:.0f} cm de J1 y {h / 10:.0f} cm del piso; la pinza centrada: '
          f'adelante {fila[-3] / 10:+.1f}, izquierda {fila[-2] / 10:+.1f}, arriba {fila[-1] / 10:+.1f} cm '
          f'(respecto del ajuste de hoy: {dp @ u / 10:+.1f}, {dp @ izq / 10:+.1f}, {dp[2] * 1.43 / 10:+.1f})')
    d = {}
json.dump(d, open(PEND, 'w'))
if modo == 'ver' and CSV.exists():
    print(CSV.read_text())
