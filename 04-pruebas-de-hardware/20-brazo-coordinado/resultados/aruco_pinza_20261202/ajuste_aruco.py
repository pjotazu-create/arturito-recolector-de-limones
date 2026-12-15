"""Ajuste del ArUco de la pinza (2/12): marcador medido por la cámara (solvePnP, y estéreo cuando lo ven las dos) contra
la cinemática con los ángulos reales. Incógnita: el desplazamiento del marcador respecto de la muñeca en el marco de la
herramienta (a lo largo de los dedos, de costado, arriba). Uso: ajuste_aruco.py <tools> <dir_datos>"""
import sys, csv, json, glob, os
import numpy as np, cv2, yaml
sys.path.insert(0, sys.argv[1]); D = sys.argv[2]; sys.argv = sys.argv[:1]
import punta as p, ajuste_camara as ajc, cinematica as k

LADO = 33.6
cal = {s: yaml.safe_load(open(f'{D}/{s}.yaml')) for s in ('left', 'right')}
K = {s: np.array(cal[s]['camera_matrix']['data']).reshape(3, 3) for s in cal}
Dd = {s: np.array(cal[s]['distortion_coefficients']['data']) for s in cal}
Rr = {s: np.array(cal[s]['rectification_matrix']['data']).reshape(3, 3) for s in cal}
P = {s: np.array(cal[s]['projection_matrix']['data']).reshape(3, 4) for s in cal}
B = -P['right'][0, 3] / P['right'][0, 0] * 1000   # mm
KR = P['left'][:, :3]
obj = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]], float) * LADO / 2
R_tf, t_tf, _, _ = ajc.cargar_tf(p.CAL_CAMARA, p.CAL_BRAZO, p.RADIO_LIMON, p.CAL_SIN)
cin = lambda v: np.array([-v[1], v[0], v[2]])
def a_cin(pc):   # punto en el marco rectificado izquierdo (mm) -> cinematica
    return cin(R_tf @ pc + t_tf)

filas = {}
for f in sorted(glob.glob(f'{D}/*/poses.csv')):
    for r in csv.DictReader(open(f)):
        if r['id'] != '11':
            continue
        filas.setdefault(r['pose'], {'q': [float(r[c]) for c in ('q1', 'q2', 'q3')]})[r['lado']] = \
            np.array(json.loads(r['esquinas_px']), float)

res = []
for pose, d in sorted(filas.items()):
    q = d['q']; rect = {}
    for s in ('left', 'right'):
        if s in d:
            rect[s] = cv2.undistortPoints(d[s].reshape(-1, 1, 2), K[s], Dd[s], R=Rr[s], P=P[s]).reshape(-1, 2)
    est = {}
    for s, c in rect.items():
        ok, rv, tv = cv2.solvePnP(obj, c, KR, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        pc = tv.ravel() + (np.array([B, 0, 0]) if s == 'right' else 0)   # centro rectificado derecho -> izquierdo
        est['pnp_' + s] = pc
    if len(rect) == 2:   # estéreo: disparidad de las 4 esquinas
        disp = rect['left'][:, 0] - rect['right'][:, 0]
        z = P['left'][0, 0] * B / disp
        X = (rect['left'][:, 0] - KR[0, 2]) * z / KR[0, 0]; Y = (rect['left'][:, 1] - KR[1, 2]) * z / KR[1, 1]
        pts = np.column_stack([X, Y, z]); est['estereo'] = pts.mean(0)
        est['lado_estereo'] = float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)]))
    tip, ptsk = k.directa(*q); mun = np.array(ptsk[2]); tip = np.array(tip)
    u = tip[:2] - np.array(ptsk[0])[:2]; u = np.r_[u / np.linalg.norm(u), 0]   # radial horizontal (hacia los dedos)
    v = np.cross([0, 0, 1], u)                                                 # costado (a la izquierda de u)
    res.append(dict(pose=pose, q=q, mun=mun, tip=tip, M=np.column_stack([u, v, [0, 0, 1]]), est=est))

def ajustar(clave):
    A, b, usados = [], [], []
    for r in res:
        if clave in r['est']:
            m = a_cin(r['est'][clave]); A.append(r['M']); b.append(m - r['mun']); usados.append((r, m))
    A, b = np.vstack(A), np.concatenate(b)
    off = np.linalg.lstsq(A, b, rcond=None)[0]
    errs = [(r['pose'], m - (r['mun'] + r['M'] @ off)) for r, m in usados]
    return off, errs

print(f'baseline {B:.1f} mm; poses con id 11: {len(res)}')
lados = [r['est']['lado_estereo'] for r in res if 'lado_estereo' in r['est']]
print(f'lado del marcador por estéreo: {np.mean(lados):.1f} ± {np.std(lados):.1f} mm (impreso 33,6)')
for r in res:
    if 'estereo' in r['est']:
        r['dz'] = r['est']['pnp_left'][2] - r['est']['estereo'][2]
print('profundidad PnP izq - estéreo: media %.1f mm' % np.mean([r['dz'] for r in res if 'dz' in r]))
for clave in ('pnp_left', 'pnp_right', 'estereo'):
    off, errs = ajustar(clave)
    e = np.array([x for _, x in errs])
    print(f'\n== {clave} ({len(errs)} poses): marcador respecto de la muñeca: a lo largo {off[0]:+.0f}, costado (izq de los dedos) '
          f'{off[1]:+.0f}, arriba {off[2]:+.0f} mm (modelo)')
    print(f'   residuo: rms {np.sqrt((e ** 2).sum(1).mean()):.1f} mm; por eje (x der, y adel, z) rms {np.round(np.sqrt((e ** 2).mean(0)), 1)}')
    for (pose, x), r in zip(errs, [r for r in res if clave in r['est']]):
        print(f'   {pose} q {r["q"]}  error {np.round(x, 0)}  |{np.linalg.norm(x):.0f}|')
    np.save(f'{D}/off_{clave}.npy', off)

print('\n== inclinación del marcador (PnP izq, en el marco del brazo): ¿la herramienta queda horizontal?')
for r in res:
    d = filas[r['pose']]
    if 'left' not in d:
        continue
    c = cv2.undistortPoints(d['left'].reshape(-1, 1, 2), K['left'], Dd['left'], R=Rr['left'], P=P['left']).reshape(-1, 2)
    ok, rv, tv = cv2.solvePnP(obj, c, KR, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    Rm = cv2.Rodrigues(rv)[0]
    n = cin(R_tf @ Rm[:, 2]); arriba = cin(R_tf @ -Rm[:, 1])   # normal y "arriba" del marcador
    print(f"   {r['pose']} q2 {r['q'][1]:5.1f} q3 {r['q'][2]:5.1f}  arriba del marcador: {np.degrees(np.arcsin(arriba[2])):5.1f}° de la vertical-ish, "
          f"normal elevación {np.degrees(np.arcsin(n[2])):5.1f}°")
