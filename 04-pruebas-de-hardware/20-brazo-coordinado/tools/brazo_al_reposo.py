"""Emergencia (2/12): llevar el brazo al reposo (3, 17, 4) desde la Pi cuando la app no puede (homing trabado, enlace
caído). Planea con punta.py (el mismo rest_plan del puente: camino dentro de la franja y sin choques) y manda los mv por
/brazo/comando a media velocidad, esperando el "Llegó" de cada uno. Plegado en la canasta (J1 > 111): primero J1 a 100
plegado, como el puente. Cualquier corte o rechazo: "s" (frena donde está) y termina.
Uso (en la Pi): python3 ~/scripts/brazo_al_reposo.py        (solo muestra el plan: agregar --mover para moverlo)"""
import os, sys, time, re
sys.path.insert(0, os.path.expanduser('~/scripts/20-brazo-coordinado/tools'))
mover = '--mover' in sys.argv
sys.argv0 = list(sys.argv)
sys.argv = sys.argv[:1]
import rclpy
from std_msgs.msg import String
import punta as p

rclpy.init(); n = rclpy.create_node('brazo_al_reposo'); est, resp = [None], []
n.create_subscription(String, '/brazo/estado', lambda m: est.__setitem__(0, m.data), 10)
n.create_subscription(String, '/brazo/respuesta', lambda m: resp.append(m.data), 50)
pub = n.create_publisher(String, '/brazo/comando', 1)
def girar(s):
    fin = time.time() + s
    while time.time() < fin:
        rclpy.spin_once(n, timeout_sec=.05)
def mandar(t):
    pub.publish(String(data=t)); print('  <<', t, flush=True)
girar(2.)
m = re.search(r'q=(-?[\d.]+),(-?[\d.]+),(-?[\d.]+);.*?;c=(\d+)', est[0] or '')
if m is None:
    sys.exit(f'sin /brazo/estado ({est[0]}): ¿agente del brazo corriendo?')
q = tuple(float(m.group(i)) for i in (1, 2, 3))
if m.group(4) != '111':
    sys.exit(f'el brazo no tiene los ceros ({est[0]}): hace falta el homing (h) con el brazo bajo')
print('brazo en', q)
pasos = []
if q[0] > 111. and q[1] >= 42.3 and q[2] >= 62.:   # en la canasta, plegado: J1 a 100 plegado (como el puente)
    pasos.append((100., q[1], q[2])); q = pasos[-1]
if '--salir' in sys.argv0:   # 2/12: la pinza en el limón: primero recta hacia atrás (como "ajustar"), sin arrastrarlo
    sa, _ = p.planear_salida_max(q)
    if sa:
        pasos += [tuple(round(v, 2) for v in x) for x in sa]; q = sa[-1]
plan, avisos = p.con_margen(p.MARGEN_SALIDA_CARGA, p.planear_q, (max(3., q[0]), q[1], q[2]), p.REPOSO)
if plan is None:
    sys.exit(f'sin camino seguro al reposo: {avisos}. Moverlo con el joystick de la app (siempre deja volver adentro)')
pasos += [tuple(round(v, 2) for v in x) for x in plan]
print('plan:', pasos, avisos)
if not mover:
    sys.exit('(solo el plan: agregá --mover para moverlo)')
mandar('vel 0.5 4 0.5'); girar(.3)
try:
    for o in pasos:
        resp.clear(); mandar('mv ' + ' '.join(f'{v:.2f}' for v in o)); fin = time.time() + 60
        while True:
            girar(.1)
            malo = [r for r in resp if 'CORTADO' in r or 'MV_ERROR' in r or 'Fuera de' in r or 'rechaz' in r.lower()
                    or 'sale de la franja' in r]
            if malo:
                raise RuntimeError(malo[0])
            if any('Llegó' in r for r in resp):
                break
            if time.time() > fin:
                raise RuntimeError('no llegó en 60 s')
except (RuntimeError, KeyboardInterrupt) as e:
    mandar('s'); print('CORTADO:', e)
finally:
    mandar('vel 1 4 0.5'); girar(.5); print('quedó en', est[0])
