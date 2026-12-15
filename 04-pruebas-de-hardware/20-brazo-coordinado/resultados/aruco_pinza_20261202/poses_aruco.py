"""Sesión ArUco de la pinza (2/12): poses de agarre (r, ángulo adelante de J1, z del modelo) y los mv para ir de una a otra
pasando por el plegado (J1, 17, 4) al cambiar de J1. Solo planea (punta.planear_q / revisar_camino). Imprime JSON."""
import sys, json, math
sys.path.insert(0, sys.argv[1]); sys.argv = sys.argv[:1]
import punta as p, cinematica as k

R_MM, ANG, Z = (500., 560., 620.), (15., 30., 45.), (100., 160., 210.)
poses = []
for a in ANG:
    for r in R_MM:
        for z in (Z if r != 560. else Z[::-1]):   # serpenteo: menos movimiento
            x, y = -r * math.cos(math.radians(a)), r * math.sin(math.radians(a))
            q, mot = k.inversa(x, y, z)
            if q is None or mot:
                print(f'# sin IK ({r:.0f}, {a:.0f}°, z {z:.0f}): {mot}', file=sys.stderr)
                continue
            poses.append({'r': r, 'ang': a, 'z': z, 'q': [round(v, 2) for v in q], 'xyz': [round(x), round(y), z]})

pasos, s = [], tuple(p.REPOSO)
def ir(o, etiqueta):
    global s
    pl, av = p.planear_q(s, o)
    if pl is None:
        return False, av
    pasos.append({'mv': [list(m) for m in pl], 'foto': etiqueta, 'avisos': av})
    s = tuple(pl[-1])
    return True, av
ok = 0
for i, po in enumerate(poses):
    q = tuple(po['q'])
    if abs(q[0] - s[0]) > .05:   # cambiar J1: primero recogido (J2 17, J3 4) y girar ahí
        for o in ((s[0], 17., 4.), (q[0], 17., 4.)):
            if max(abs(a - b) for a, b in zip(o, s)) > .05:
                good, av = ir(o, None)
                if not good:
                    print(f'# no puedo recoger/girar: {av}', file=sys.stderr); sys.exit(1)
    good, av = ir(q, f"P{i + 1:02d} r{po['r']:.0f} a{po['ang']:.0f} z{po['z']:.0f}")
    if good:
        pasos[-1].update(po); ok += 1
    else:
        print(f"# pose saltada {po}: {av}", file=sys.stderr)
for o in ((s[0], 17., 4.), tuple(p.REPOSO)):
    good, av = ir(o, None)
    if not good:
        print(f'# vuelta al reposo: {av}', file=sys.stderr); sys.exit(1)
print(json.dumps(pasos))
print(f'# {ok} poses con foto, {len(pasos)} pasos', file=sys.stderr)
