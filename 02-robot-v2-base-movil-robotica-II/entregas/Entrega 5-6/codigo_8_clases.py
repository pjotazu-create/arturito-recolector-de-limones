# Propuesta de código para la versión 1.2 de la Entrega 5/6 (Robótica II, Grupo 2).
# Reemplaza la configuración de clases de la celda 0 y agrega el cálculo de puntos
# (base y centroide) que pide la consigna. No está pegado todavía en el cuaderno.

# ---------------------------------------------------------------- celda 0 (configuración)
# Clases adaptadas de la consigna (robot cortapasto) al robot recolector de limones.
CLASES_ENT = ["pasto", "arbol", "planta", "tierra", "camino", "barrera", "obstaculo", "limon"]
ID_PASTO, ID_ARBOL, ID_PLANTA, ID_TIERRA, ID_CAMINO, ID_BARRERA, ID_OBST, ID_LIMON = range(8)

# Traducción de los nombres de cada dataset a las clases finales. El orden importa:
# "lemon tree" tiene que caer en arbol antes de que la regla de limón lo capture.
MAPA_CLASES = [
    (r"tree|[aá]rbol|trunk|tronco|palm", ID_ARBOL),
    (r"lim[oó]n|lemon|lime|citr", ID_LIMON),
    (r"^(grass|pasto|lawn|c[eé]sped)$", ID_PASTO),          # "no grass" queda afuera
    (r"tierra|dirt|soil|suelo|mud|barro", ID_TIERRA),
    (r"road|camino|caminero|path|sidewalk|sendero|trail|calle|vereda", ID_CAMINO),
    (r"barrera|barrier|fence|cerco|wall|pared|muro|borde|curb|hedge|seto", ID_BARRERA),
    (r"planta|plant|maceta|potted|hoja", ID_PLANTA),
    (r"obst|rock|roca|piedra|stone|palo|person|persona|people|animal|box|caja|ball|pelota|banco|bench|bucket|balde|\bcar\b|automobile", ID_OBST),
]
CLASES_OBLIGATORIAS = CLASES_ENT          # la consigna pide detectar las 7 (+ limón)

# Colores RGB por clase para las figuras.
COL = {ID_PASTO: (120, 220, 80), ID_ARBOL: (0, 130, 0), ID_PLANTA: (0, 200, 160),
       ID_TIERRA: (150, 100, 50), ID_CAMINO: (30, 144, 255), ID_BARRERA: (160, 60, 200),
       ID_OBST: (230, 40, 40), ID_LIMON: (255, 215, 0)}

# Datasets candidatos (todos de segmentación, licencia CC BY 4.0 en Roboflow Universe).
# Hay que verificar cada uno abriéndolo antes de usarlo. Imágenes aproximadas entre paréntesis.
DATASETS = [
    {"nombre": "entorno", "secreto": "ROBOFLOW_API_KEY",            # propio (29), árbol y camino
     "workspace": "pedros-workspace-ogqhg", "proyecto": "test_02-kkodm", "version": 3},
    {"nombre": "limones", "secreto": "ROBOFLOW_API_KEY_LIMONES",    # propio (50), limón con cajas
     "workspace": "hectors-workspace-e5dhh", "proyecto": "limones-amarillos", "version": 3},
    {"nombre": "patio", "secreto": "ROBOFLOW_API_KEY",              # (119) pasto, tierra, árbol, planta, borde, obstáculo, piedra
     "workspace": "derliss-workspace", "proyecto": "grass-ilyei", "version": 1},
    {"nombre": "vereda", "secreto": "ROBOFLOW_API_KEY",             # (275) pasto, camino, vereda, persona, obstáculo
     "workspace": "sidewalkdetection", "proyecto": "sidewalk-1pkk4", "version": 23},
    {"nombre": "jardin", "secreto": "ROBOFLOW_API_KEY",             # (103) pasto, árbol, cerco, camino
     "workspace": "marvins-workspace-af10u", "proyecto": "lawn-grass-segmentation", "version": 1},
    {"nombre": "limonero", "secreto": "ROBOFLOW_API_KEY",           # (84) limonero entero
     "workspace": "limoneros", "proyecto": "lemon-tree", "version": 1},
    {"nombre": "limonero2", "secreto": "ROBOFLOW_API_KEY",          # (113) limonero entero
     "workspace": "thesis-90jtx", "proyecto": "lemon-tree-precise-1", "version": 1},
]


# ---------------------------------------------------------------- celda 3 (funciones)
def centroide(mascara):
    """Centroide (x, y) en píxeles del área reconocida, o None si la máscara está vacía."""
    M = cv2.moments(mascara.astype(np.uint8))
    if M["m00"] == 0:
        return None
    return M["m10"] / M["m00"], M["m01"] / M["m00"]


def punto_base(mascara, franja=0.03):
    """Punto medio de la base: promedio en x de los píxeles del 3 % más bajo del objeto,
    a la altura de la fila más baja. Para un árbol o una planta es donde el tronco toca el suelo."""
    ys, xs = np.nonzero(mascara)
    if len(ys) == 0:
        return None
    y_max = ys.max()
    alto = max(1, int(franja * (y_max - ys.min() + 1)))
    en_base = ys >= y_max - alto
    return float(xs[en_base].mean()), float(y_max)


def puntos_clave(dets):
    """Para cada detección devuelve los puntos que pide la consigna:
    árbol -> base; planta -> base y centroide; limón -> centroide (objetivo del brazo)."""
    salida = []
    for c, cf, m in dets:
        p = {"clase": CLASES_ENT[c], "conf": cf}
        if c in (ID_ARBOL, ID_PLANTA):
            p["base"] = punto_base(m)
        if c in (ID_PLANTA, ID_LIMON):
            p["centroide"] = centroide(m)
        if len(p) > 2:
            salida.append(p)
    return salida


def dibujar_puntos(img, puntos):
    """Base = círculo naranja; centroide = cruz magenta."""
    for p in puntos:
        if p.get("base"):
            x, y = map(int, p["base"])
            cv2.circle(img, (x, y), 8, (255, 90, 0), -1)
            cv2.circle(img, (x, y), 8, (255, 255, 255), 2)
        if p.get("centroide"):
            x, y = map(int, p["centroide"])
            cv2.drawMarker(img, (x, y), (255, 0, 255), cv2.MARKER_CROSS, 18, 3)
    return img

# En predecir_entorno(), después de armar `dets`, agregar:
#     pts = puntos_clave([(c, cf, m) for c, cf, _, m in dets])
#     img = dibujar_puntos(img, pts)
# y devolver también `pts` para imprimir la tabla de puntos en la sección 5.
