---
**UNIVERSIDAD NACIONAL DE ASUNCIÓN**

**FACULTAD DE INGENIERÍA**

# **ROBÓTICA I**

TRABAJO PRÁCTICO FINAL 2026S2

## **"Robot móvil recogedor de frutas"**

<!-- celda -->

---
### **Grupo [2]:**

---

*   Pablo Junior Otazu Lujan
*   Gabriela Belén Orrego Arzamendia
*   Héctor Dejesús Velázquez Ojeda
*   Mathias Ramón Aguilar Delvalle

**ENTREGA [9]:** Integración y control — Informe final

**Fecha:** 27/11/2026 (actualizado al 03/12/2026)

**Versión:** [1.1]

<!-- celda -->

---
## **Resumen**

Este cuaderno es el informe final del trabajo práctico. Reúne lo hecho en las Entregas 1 a 8, corrige lo que cambió en el camino y presenta el resultado de la integración: el robot «Arturito R2D2», una base móvil con un brazo de tres articulaciones, una pinza con muñeca giratoria y un par de cámaras, que se ubica junto al limonero, detecta los limones, los arranca y los deposita en una canasta que lleva encima.

Esta versión (1.1) actualiza el informe al 03/12: la cosecha se maneja desde la app Arturito, con tres tareas (Recolector estático, Rodear árbol e Hilera), el robot se ubica junto a la maceta con un lidar, el brazo se reimprimió con una biela nueva y el punto de agarre se recalibró. Las secciones que cambiaron son la 1, la 2, la 3, la 4, la 5, la 6, la 7, la 8, la 9, la 10, la 11, la 12 y la 13.

#### Estado del sistema al cierre del informe

| Subsistema | Estado |
| :--- | :--- |
| Base móvil y seguridad | Mando desde la app Arturito en el celular; frena sola a 20 cm de un obstáculo; paragolpes, seta, detección de vuelco y corte por batería baja |
| Brazo (J1, J2, J3) | Control en lazo cerrado; J2 y J3 coordinadas dentro de la zona segura del cuatro barras; repetibilidad de 0,06° a 0,2°. Reimpreso el 30/11 con una biela nueva |
| Pinza y muñeca | Sujeta limones de 51 mm (abre 73 mm); la muñeca gira ±90° para desprenderlos |
| Visión | YOLO26n en la Raspberry Pi 5: detector v4 a 640 px (P = 0,963 y R = 0,948 con 10 fotos propias; la v2 de la Entrega 8 dio P = 0,894 y R = 0,832) y posición 3D corregida con un ajuste fino de 9 puntos (error típico de ±0,7 cm lateral, ±0,9 cm en altura y ±2,4 cm en profundidad) |
| Ubicación junto al árbol | Lidar TFmini-S lateral: el robot se corre solo para quedar a 32–34 cm de la maceta (hasta 2 reintentos) |
| Cosecha autónoma | Tres tareas desde la app: Recolector estático (3 de 3 el 23/11), Rodear árbol en 4 paradas (3 de 3 el 1/12) e Hilera de 1 a 3 árboles (2 de 2 en el primer árbol el 2/12) |


<p align="center">
<img src="https://lh3.googleusercontent.com/d/ID_FIG01=w2400" width="500">
  <br>
  <b>Fig. 1.</b> El robot «Arturito R2D2» cosechando afuera: brazo, pinza, mástil de las cámaras y canasta con los limones.
</p>

<!-- celda -->

---
## **1. Tarea y alcance**

<!-- celda -->

#### Objetivo

Desarrollar e integrar una plataforma robótica autónoma capaz de detectar, localizar, alcanzar y cosechar limones sin dañar el fruto, coordinando la navegación de la base, la visión tridimensional, el control del brazo y los actuadores de la herramienta.

#### Secuencia de trabajo del robot

<div align="center">

Ubicarse junto al árbol $\rightarrow$ Escanear $\rightarrow$ Detectar $\rightarrow$ Localizar en 3D $\rightarrow$ Aproximar $\rightarrow$ Sujetar $\rightarrow$ Traccionar y girar $\rightarrow$ Retirar $\rightarrow$ Depositar $\rightarrow$ Siguiente limón o siguiente parada

</div>

#### Cambios respecto de la consigna y del plan inicial

| Tema | Plan inicial | Solución final | Motivo |
| :--- | :--- | :--- | :--- |
| Desplazamiento | Recorrido lineal de 1,20 m | Tres tareas: una parada junto al árbol, 4 paradas alrededor o una hilera de 1 a 3 árboles | Una parada alcanza ≈ 31 % de los limones; 4 paradas, el 100 % (prueba 26) |
| Extracción | Succión | Pinza de dos dedos: tracción de 2 cm, giro de la muñeca y arrastre de la rama | Imita la cosecha manual [2], [3] |
| Depósito | Cajones clasificados por tamaño | Una canasta sobre la base | La clasificación no llegó a implementarse |
| Localización del árbol | — | Lidar TFmini-S que mide la distancia a la maceta (una marca ArUco en la maceta se usó solo en las primeras pruebas) | La IMU no tiene brújula, el GPS tiene ≈ 21 m de error (σ medida) y el lidar da la distancia a la maceta en cada parada |
| Operación | Programa de misión en la Pi | App Arturito en el celular, conectada a un puente en la Pi | El operador elige la tarea, ve la cámara y puede detener el robot |

<!-- celda -->

---
## **2. Recorrido del proyecto**

<!-- celda -->

Cada entrega tiene su propio cuaderno y su carpeta en el Drive, con las imágenes, los artículos y las evidencias que la respaldan.

| Entrega | Fecha | Tema | Lo que quedó en el diseño final | Cuaderno | Carpeta |
| :---: | :---: | :--- | :--- | :---: | :---: |
| 1 | 18/08 | Morfología y arquitectura | Brazo articulado RRR + muñeca + pinza sobre base móvil | [Entrega 1](https://colab.research.google.com/drive/1Ltd5p6Lq3HyzwvGrcAJnMvAD3GCphSxD) | [Carpeta](https://drive.google.com/drive/folders/1KLtyCSA4u9uv7SOvmWjEF8aYAyjyzecy) |
| 2 | 27/08 | Diseño preliminar | Concepto de pinza con agarre y torsión | [Entrega 2](https://colab.research.google.com/drive/1lps3s6gnkc93p9WymxKzls_sqqeZXVQv) | [Carpeta](https://drive.google.com/drive/folders/1nXj8BahvRe38q4iQLY7ArUY7yPdVS07O) |
| 3 | 13/09 | Cinemática directa | Modelo geométrico y DH con el cierre del cuatro barras | [Entrega 3](https://colab.research.google.com/drive/1PFKagJ53QLwO6Cc_TZpM57lRlltGWZYR) | [Carpeta](https://drive.google.com/drive/folders/1sWFpIJqjQAOVR080sJgbWZhThWlI3i-U) |
| 4 | 23/09 | Cinemática inversa | Método en dos etapas (recalculado aquí con el balancín de 90 mm) | [Entrega 4](https://colab.research.google.com/drive/11de830SOgnsykDCb0t3x-RM53J1F49R2) | [Carpeta](https://drive.google.com/drive/folders/131Ic1-VF8VYrxtsPvdpfBfK8vZduF9w9) |
| 5 | 27/09 | Motores en lazo abierto | Modelo de primer orden del 36GP-555 | [Entrega 5](https://colab.research.google.com/drive/1Rrn4dWGVKXe_XMmJ5GAswFPNMkFraPts) | [Carpeta](https://drive.google.com/drive/folders/1J_SVqib-3sdKWRr_Rzmlh3v7vJH1lyjB) |
| 6 | 04/10 | Control en lazo cerrado | Control en cascada P + PI con compensación de zona muerta | [Entrega 6](https://colab.research.google.com/drive/1sFDSmahgVNA_Mv-j_dXyPVC5CnD05ANs) | [Carpeta](https://drive.google.com/drive/folders/1APAea6dg3GC0EV6JO6RZKu5142ZqOOEa) |
| 7 | 18/10 | Diseño final y montaje | Balancín alargado a 60 mm (90 mm en el diseño final), PLA-CF, IBT-2, motores 36-555 en J2 y J3 | [Entrega 7](https://colab.research.google.com/drive/1n5vEfSEfTQcbQZ_wEXqIo_hP_W6MWpTt) | [Carpeta](https://drive.google.com/drive/folders/1OcwLbmNgLVJzRCwKmk2IdGpUL9unyhHC) |
| 8 | 01/11 | Visión artificial | YOLO26n en la Raspberry Pi 5 y visión estéreo | [Entrega 8](https://colab.research.google.com/drive/14EYIK5PjD4RKbt4TvPuuG4uEJSVy7NhZ) | [Carpeta](https://drive.google.com/drive/folders/1jMpml2V6CARzGf1UwgtPQUHwf8NQ-H_Q) |


Cada componente (sensor, motor y servomotor) fue validado inicialmente de forma individual mediante su propio programa de prueba. Solo tras confirmar su correcto funcionamiento se los integró en un sistema completo. La Fig. 2 muestra la línea de tiempo de ese proceso.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/ID_LINEA=w2400" width="900">
  <br>
  <b>Fig. 2.</b> Etapas de las pruebas de integración, del 23/09 al 03/12/2026, con los hitos de la cosecha.
</p>

<!-- celda -->

---
## **3. Morfología y diseño final**

<!-- celda -->

El robot tiene dos partes: una base móvil de tracción diferencial y un brazo articulado RRR montado atrás a la izquierda de la base. El brazo sigue la arquitectura del uArm Swift o del Dobot Magician [5]: los motores del hombro y del codo están en la base, y el codo se acciona mediante un mecanismo de cuatro barras, de modo que el antebrazo no carga el peso de un motor [4], [6].

| Articulación | Función | Rango de diseño | Actuador y transmisión |
| :--- | :--- | :---: | :--- |
| J1 (base) | Orienta el brazo hacia el limón | 45° a 225° | 36GP-555 + correa GT2 18 → 84 |
| J2 (hombro) | Levanta la barra principal | −25° a 135° | 36-555 + engranajes helicoidales dobles 15 → 75 |
| J3 (codo) | Mueve el balancín del cuatro barras | −50° a 50° | 36-555 + engranajes helicoidales dobles 15 → 75 |
| J4 (muñeca) | Gira la pinza para desprender el limón | −90° a 90° | Servo RDS3218 |
| Pinza | Sujeta el limón | 0 a 73 mm | Servo RDS3218 |

En J1, 90° apunta hacia la izquierda del robot, que es el lado donde se estaciona el árbol. J2 y J3 no son independientes: el cuatro barras solo se puede armar en una franja de combinaciones de $(q_2, q_3)$, medida en el robot con un joystick (prueba 17), que el firmware usa como límite de seguridad.

El concepto es el mismo que el de los robots industriales de paletizado, como el KUKA KR 40 PA (4 ejes, 40 kg de carga y 2091 mm de alcance) [15]: el motor del codo queda cerca del hombro y mueve el antebrazo a través de un sistema de barras, y es ese sistema, no los servos, el que mantiene la pinza paralela mientras el brazo sube, baja o se estira [6]. La diferencia es que el KUKA usa un paralelogramo y en este brazo las barras tienen largos distintos (ver la nota siguiente); aun así, en el robot la pinza se mantiene paralela por el sistema de barras. Los servos solo giran la pinza sobre su eje (J4) y la abren o cierran.

> Nota. En las Entregas 1, 3 y 7 se llamó "paralelogramo" al mecanismo del codo. En rigor no lo es: la barra principal (350,22 mm) y el acoplador (338 mm) tienen largos distintos, igual que los balancines (90 y 40 mm). Por eso el ángulo del antebrazo $q_{3O}$ no es lineal en $q_3$ y se obtiene con el cierre del cuatro barras (sección 4).


<p align="center">
<img src="https://drive.google.com/uc?export=view&id=1HGrjBzB5KM3XzJsMMhDXzSZXTtaJGPwf" width="800">
  <br>
  <b>Fig. 3.</b> Cadena cinemática del brazo, desde la base móvil hasta la pinza.
</p>

<p align="center">
<img src="https://lh3.googleusercontent.com/d/1td_e7FDFk147raequAbt8UfOK3QgaofG=w2400" width="800">
  <br>
  <b>Fig. 4.</b> Cuatro barras del codo con el balancín rojo de 90 mm del diseño final, a escala.
</p>



<!-- celda -->

#### Medidas y masas

| Símbolo | Elemento | Medida [mm] |
| :---: | :--- | :---: |
| $h_1$ | Altura del hombro | 150,00 |
| $l_2$ | Barra principal | 350,22 |
| $l_3$ | Antebrazo (codo → muñeca $P_3$) | 329,51 |
| $l_4$ | Acoplador | 338,00 |
| $l_{3,0}$ | Balancín de entrada (rojo) | 90,00 |
| $l_{3,1}$ | Balancín de salida | 40,00 |
| $L_p$ | Pinza | 190,00 |

El balancín rojo cambió dos veces a lo largo del proyecto. Empezó con 40 mm (Entregas 1 a 4); con ese largo el cuatro barras no cumplía el criterio de Grashof y tenía puntos muertos. En la Entrega 7 se alargó a 60 mm y, en el último cambio, a 90 mm, que es el largo del robot final y el que usan todos los cálculos de este informe. Con 90 mm el mecanismo cumple Grashof: la barra más corta más la más larga suman $40 + 350{,}22 = 390{,}22$ mm, menos que las otras dos, $90 + 338 = 428$ mm. El codo recorre ≈ 149° con un ángulo de transmisión entre 15° y 165°.

| Balancín rojo $l_{3,0}$ | Entregas | Grashof ($s + l$ frente a $p + q$) | Recorrido del codo |
| :---: | :--- | :---: | :---: |
| 40 mm | 1 a 4 | 390,22 > 378: no cumple | ≈ 113° |
| 60 mm | 7 y 8 | 390,22 ≤ 398: cumple | ≈ 147° |
| 90 mm | Diseño final (9) | 390,22 ≤ 428: cumple | ≈ 149° |

Reimpresión del 30/11. El 26/11 se rompió una pieza del brazo y se reimprimió la biela del cuatro barras (350 mm entre agujeros). Con la pieza nueva se volvieron a medir la franja de $(q_2, q_3)$ con el joystick, el modelo de la punta (12 poses medidas con cinta, 17 mm de error medio) y el ajuste fino del agarre (sección 7). En el robot, el giro de J1 hacia afuera queda limitado por el mástil de las cámaras, que el brazo toca si sigue girando.

| Componente | Masa [g] |
| :--- | ---: |
| Barra principal (estimada del CAD) | 515,9 |
| Antebrazo sin pinza (estimado del CAD) | 362,6 |
| Pinza anterior armada con sus dos servos (pesada en la Entrega 7) | 246 |
| Limón de diseño | 200 |
| Total de piezas impresas (17 piezas, pesadas) | 1177 |

#### Materiales

Las piezas del brazo y de la pinza se imprimieron en PLA con fibra de carbono (Elegoo Neptune 4), más rígido que el PLA común [7], con las capas a lo largo de los eslabones [8]. La base es de madera de 1 cm.

#### Transmisiones: engranajes helicoidales dobles

En J2 y J3, el motor mueve la articulación a través de un par de engranajes de 15 y 75 dientes (5:1). La primera versión usaba engranajes helicoidales simples, y con el peso del brazo saltaban dientes de vez en cuando: la articulación perdía la posición sin que el encoder lo detectara, porque el encoder está en el motor y el salto ocurre después.

Por eso se reemplazaron por engranajes helicoidales dobles (dentado en "V", tipo espina de pescado), con dos hileras de dientes inclinadas en sentidos opuestos:

- Más dientes en contacto a la vez: la carga se reparte y es más difícil que un diente salte.
- Empuje axial compensado: cada hilera empuja hacia un lado y las fuerzas se anulan, así que el engranaje no tiende a desplazarse sobre su eje ni a separarse del piñón.
- Menos juego y menos ruido, porque los dientes engranan en forma gradual.

Con los engranajes dobles, los saltos de dientes disminuyeron considerablemente.

| Articulación | Transmisión inicial | Transmisión final | Motivo del cambio |
| :--- | :--- | :--- | :--- |
| J1 | Correa GT2 18 → 84 (4,67:1) | Sin cambios | — |
| J2 y J3 | Helicoidales simples 15 → 75 (5:1) | Helicoidales dobles 15 → 75 (5:1) | Saltaban dientes con el peso del brazo |

#### Pinza

La pinza agarra el limón, tracciona 2 cm para tensar el pedúnculo y gira para cortarlo [2], [3]. En el diseño final tiene dos dedos accionados por un servo a través de un brazo en estrella y cuatro uniones con pernos; un segundo servo, ubicado atrás, gira toda la pinza (J4). El conjunto mide ≈ 198 × 160 × 128 mm. Abre 73 mm y sujeta firme un limón de 51 mm (medido el 18/11), lo que deja margen si el brazo llega algo corrido. Los dos servos DSSERVO RDS3218 se alimentan a 6 V desde un convertidor independiente.

<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1rL35StXvDwxIsOmN8bIoPRTdQoLtfUE4" width="400">
  <br>
  <b>Fig. 5.</b> Modelo CAD del brazo.
</p>

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/ID_PINZA=w2400" width="400">
  <br>
  <b>Fig. 6.</b> Diseño final de la pinza con la muñeca (J4).
</p>



<!-- celda -->

---
## **4. Cinemática definitiva**

<!-- celda -->

El desarrollo completo de la cinemática está en las Entregas 3 (directa) y 4 (inversa). Aquí se resume con la geometría final (balancín de 90 mm) y se verifica con código.

Directa. El cierre del cuatro barras da el ángulo del antebrazo a partir de $\gamma_4 = q_2 + q_3 - \frac{\pi}{2}$:

$$
q_{3O}=\operatorname{atan2}\!\left(l_{3,0}\sin\gamma_4,\; l_2-l_{3,0}\cos\gamma_4\right)-\cos^{-1}\!\left(\frac{L^2+l_{3,1}^2-l_4^2}{2\,L\,l_{3,1}}\right),\qquad L=\sqrt{l_2^2+l_{3,0}^2-2\,l_2\,l_{3,0}\cos\gamma_4}
$$

$$
\mathbf{P}_3=
\begin{bmatrix}
\left[l_2\cos q_2+l_3\cos(q_2+q_{3O})\right]\cos q_1\\
\left[l_2\cos q_2+l_3\cos(q_2+q_{3O})\right]\sin q_1\\
h_1+l_2\sin q_2+l_3\sin(q_2+q_{3O})
\end{bmatrix}
$$

Inversa (dos etapas).
1. Brazo equivalente: $q_1=\operatorname{atan2}(y,x)$; por ley de cosenos se obtiene $q_{3O}$ y luego $q_2$.
2. Inversión del cuatro barras: a partir de $q_{3O}$ se calcula $\gamma_4$, y de ahí $q_3=\gamma_4-q_2+\frac{\pi}{2}$.

Cada solución se acepta solo si respeta los límites articulares, la rama física del mecanismo ($-180°<\gamma_4<0°$) y un ángulo de transmisión entre 15° y 165°, y si al pasarla por la cinemática directa devuelve el punto pedido.

La celda siguiente define el modelo y las demás lo verifican.

<!-- celda -->

```python
# @title Modelo cinemático definitivo

# CINEMÁTICA DEFINITIVA — Robot "Arturito R2D2" (balancín de entrada de 90 mm)

import numpy as np
import matplotlib.pyplot as plt

h1  = 150.00    # altura del hombro
l2  = 350.22    # barra principal (verde)
l3  = 329.51    # antebrazo: articulación B -> muñeca P3 (azul)
l4  = 338.00    # acoplador (amarilla)
l30 = 90.00     # balancín de entrada (rojo), movido por J3 (40 mm en la Entrega 4, 60 mm en la Entrega 7)
l31 = 40.00     # balancín de salida (tramo corto del antebrazo)

Q1_LIM = (45.0, 225.0)     # J1: 90° = hacia la izquierda del robot (lado del árbol)
Q2_LIM = (-25.0, 135.0)    # J2
Q3_LIM = (-50.0, 50.0)     # J3 (balancín rojo)
G4_LIM = (-180.0, 0.0)     # rama física: la barra roja no cruza la verde
MU_MIN = 15.0              # ángulo de transmisión mínimo [°]
TOL = 1e-4                 # tolerancia de verificación [mm]


def _norm(a):
    return np.arctan2(np.sin(a), np.cos(a))


def _en(a_rad, lim):
    return lim[0] - 1e-9 <= np.degrees(a_rad) <= lim[1] + 1e-9


def _q1_en_rango(q1):
    """q1 se mide en [0°, 360°) para poder usar el rango 45°–225°."""
    return _en(np.mod(q1, 2*np.pi), Q1_LIM)


def cuatro_barras_directo(g4):
    """gamma4 -> (q3O, mu). Devuelve None si el mecanismo no cierra."""
    L = np.sqrt(l2**2 + l30**2 - 2*l2*l30*np.cos(g4))
    c = (L**2 + l31**2 - l4**2) / (2*l31*L)
    if abs(c) > 1:
        return None
    alfa = np.arctan2(l30*np.sin(g4), l2 - l30*np.cos(g4))
    mu = np.arccos(np.clip((l31**2 + l4**2 - L**2) / (2*l31*l4), -1, 1))
    return alfa - np.arccos(c), mu


def cuatro_barras_inverso(q3O):
    """q3O -> candidatos de gamma4 = -(delta ± epsilon)."""
    psi = -q3O
    e = np.sqrt(l2**2 + l31**2 - 2*l2*l31*np.cos(psi))
    c = (e**2 + l30**2 - l4**2) / (2*l30*e)
    if abs(c) > 1:
        return []
    delta = np.arctan2(l31*np.sin(psi), l2 - l31*np.cos(psi))
    eps = np.arccos(c)
    return [-(delta + eps), -(delta - eps)]


def cinematica_directa(q1, q2, q3):
    """(q1, q2, q3) [rad] -> (P3 [mm], q3O, mu). None si no cierra."""
    r4 = cuatro_barras_directo(q2 + q3 - np.pi/2)
    if r4 is None:
        return None
    q3O, mu = r4
    th = q2 + q3O
    r = l2*np.cos(q2) + l3*np.cos(th)
    P = np.array([r*np.cos(q1), r*np.sin(q1), h1 + l2*np.sin(q2) + l3*np.sin(th)])
    return P, q3O, mu


def config_valida(q1, q2, q3):
    fk = cinematica_directa(q1, q2, q3)
    if fk is None:
        return False
    g4 = _norm(q2 + q3 - np.pi/2)
    mu = np.degrees(fk[2])
    return (_q1_en_rango(q1) and _en(q2, Q2_LIM) and _en(q3, Q3_LIM)
            and _en(g4, G4_LIM) and MU_MIN <= mu <= 180 - MU_MIN)

def cinematica_inversa(x, y, z):
    """P3 deseado [mm] -> (lista de soluciones válidas, motivos de rechazo)."""
    sols, motivos = [], []
    r, zp = np.hypot(x, y), z - h1
    q1 = np.arctan2(y, x) if r > 1e-9 else np.pi/2
    if not _q1_en_rango(q1):
        motivos.append(f"q1 = {np.degrees(np.mod(q1, 2*np.pi)):.1f}° fuera de {Q1_LIM}")
    c3O = (r**2 + zp**2 - l2**2 - l3**2) / (2*l2*l3)
    if abs(c3O) > 1 + 1e-9:
        return [], ["fuera de alcance (demasiado lejos o demasiado cerca del hombro)"]
    a = np.arccos(np.clip(c3O, -1, 1))
    for q3O in (-a, a):
        q2 = _norm(np.arctan2(zp, r) - np.arctan2(l3*np.sin(q3O), l2 + l3*np.cos(q3O)))
        if not _en(q2, Q2_LIM):
            motivos.append(f"rama q3O={np.degrees(q3O):+.1f}°: q2 = {np.degrees(q2):.1f}° fuera de límites")
            continue
        g4s = cuatro_barras_inverso(q3O)
        if not g4s:
            motivos.append(f"rama q3O={np.degrees(q3O):+.1f}°: el cuatro barras no cierra")
        for g4 in g4s:
            q3 = _norm(g4 - q2 + np.pi/2)
            fk = cinematica_directa(q1, q2, q3)
            if fk is None or np.linalg.norm(fk[0] - [x, y, z]) > TOL:
                continue                      # otra rama de ensamble
            if config_valida(q1, q2, q3):
                sols.append(dict(q1=q1, q2=q2, q3=q3, q3O=fk[1], mu=fk[2],
                                 err=float(np.linalg.norm(fk[0] - [x, y, z]))))
            else:
                motivos.append(f"rama q3O={np.degrees(q3O):+.1f}°: q3 = {np.degrees(q3):.1f}°, "
                               f"γ4 = {np.degrees(_norm(g4)):.1f}° o μ = {np.degrees(fk[2]):.1f}° fuera de límites")
    sols.sort(key=lambda s: abs(s["q3"]))
    return sols, (motivos or ["sin solución con los límites actuales"])


def espacio_trabajo(n=40000, semilla=1):
    rng = np.random.default_rng(semilla)
    Q = np.radians(np.column_stack([rng.uniform(*Q1_LIM, n), rng.uniform(*Q2_LIM, n),
                                    rng.uniform(*Q3_LIM, n)]))
    pts, qs = [], []
    for q1, q2, q3 in Q:
        if config_valida(q1, q2, q3):
            pts.append(cinematica_directa(q1, q2, q3)[0]); qs.append((q1, q2, q3))
    return np.array(pts), np.array(qs)
```

<!-- celda -->

```python
# @title Verificación: Grashof, ida y vuelta directa → inversa y ejemplo
d, R = np.degrees, np.radians

barras = sorted([l2, l4, l30, l31])
print(f"Grashof: s + l = {barras[0] + barras[3]:.2f} mm  <=  p + q = {barras[1] + barras[2]:.2f} mm  ->",
      "CUMPLE" if barras[0] + barras[3] <= barras[1] + barras[2] else "no cumple")

# Recorrido del codo: q3O sobre toda la rama física, con ángulo de transmisión entre 15° y 165°
_g4 = np.radians(np.linspace(-179.9, -0.1, 20000))
_cb = [cuatro_barras_directo(g) for g in _g4]
_ok = [(g, r[0]) for g, r in zip(_g4, _cb) if r is not None and MU_MIN <= np.degrees(r[1]) <= 180 - MU_MIN]
print(f"El cuatro barras se arma con γ4 entre {d(_ok[0][0]):.1f}° y {d(_ok[-1][0]):.1f}°; "
      f"recorrido del codo (q3O): {d(max(q for _, q in _ok) - min(q for _, q in _ok)):.1f}°")

W, Qw = espacio_trabajo()
print(f"Espacio de trabajo: {len(W)} configuraciones válidas de 40 000 sorteadas")

# Ida y vuelta: (q1,q2,q3) -> P3 -> IK -> se tiene que recuperar (q1,q2,q3)
err_ang, err_pos, fallas = [], [], 0
for q in Qw[:3000]:
    P = cinematica_directa(*q)[0]
    sols, _ = cinematica_inversa(*P)
    if not sols:
        fallas += 1; continue
    err_ang.append(min(np.abs(np.arctan2(np.sin(np.array([s["q1"], s["q2"], s["q3"]]) - q),
                                         np.cos(np.array([s["q1"], s["q2"], s["q3"]]) - q))).max() for s in sols))
    err_pos.append(min(s["err"] for s in sols))
print(f"Ida y vuelta sobre 3000 configuraciones: {fallas} sin solución, "
      f"error angular máx. = {d(max(err_ang)):.1e}°, error de posición máx. = {max(err_pos):.1e} mm")

print("\nPoses de referencia:")
for nombre, q in [("Reposo (dentro de la zona útil)", (90, 80, -50)), ("Brazo hacia el árbol", (90, 45, -30)),
                  ("Borde de la zona útil (γ4 = -90°)", (90, 30, -30)),
                  ("Reposo provisorio de la Entrega 7", (75, 94, -50))]:
    fk = cinematica_directa(*R(q))
    if fk is None:
        print(f"  {nombre:38s} q = {q}  ->  el cuatro barras no se arma con l30 = {l30:.0f} mm")
        continue
    P, q3O, mu = fk
    print(f"  {nombre:38s} q = {q}  ->  P3 = ({P[0]:7.1f}, {P[1]:7.1f}, {P[2]:6.1f}) mm,"
          f"  q3O = {d(q3O):7.2f}°,  mu = {d(mu):5.1f}°")

objetivo = (0.0, 450.0, 250.0)   # un limón a la izquierda del robot [mm]
sols, motivos = cinematica_inversa(*objetivo)
print(f"\nIK para P3 = {objetivo} mm:")
for s in sols:
    print(f"  q1 = {d(s['q1']):.2f}°, q2 = {d(s['q2']):.2f}°, q3 = {d(s['q3']):.2f}°  "
          f"(q3O = {d(s['q3O']):.2f}°, mu = {d(s['mu']):.1f}°, error = {s['err']:.1e} mm)")
if not sols:
    print("  no alcanzable:", motivos)
print("IK para (900, 0, 150) mm:", cinematica_inversa(900, 0, 150)[1][0])
```

<!-- celda -->

```python
# @title Espacio de trabajo del punto muñeca P3
r_w = np.hypot(W[:, 0], W[:, 1])
fig, ax = plt.subplots(1, 2, figsize=(12, 5), dpi=80)
ax[0].scatter(W[:, 1], W[:, 0], s=1, c=W[:, 2], cmap="viridis", alpha=0.5, rasterized=True)
ax[0].plot(0, 0, "ks", ms=8); ax[0].invert_xaxis()
ax[0].set(xlabel="Y [mm] (+Y = izquierda del robot)", ylabel="X [mm] (+X = adelante)",
          title="Vista superior (color = altura Z)", aspect="equal")
ax[1].scatter(r_w, W[:, 2], s=1, alpha=0.4, color="royalblue")
ax[1].axhline(0, color="saddlebrown", lw=1, ls="--", label="Base del brazo (z = 0)")
ax[1].set(xlabel="Distancia horizontal al eje de J1, r [mm]", ylabel="Z [mm]",
          title="Vista lateral, plano r–Z", aspect="equal")
ax[1].legend(loc="lower left")
for a in ax: a.grid(alpha=0.3)
plt.tight_layout(); plt.show()
print(f"Alcance radial: {r_w.min():.0f} a {r_w.max():.0f} mm;  altura de P3: {W[:, 2].min():.0f} a {W[:, 2].max():.0f} mm")
print("En el robot real, la zona útil es más chica: la recorta la franja medida con el joystick (prueba 17)\n"
      "y la tapa de la base, que impide bajar P3 por debajo de ella.")
```

<!-- celda -->

#### Torque del codo

Con balancines de distinto largo, el codo gira entre 2,2 y 8 veces más que el balancín ($k = \partial q_{3O}/\partial q_3$), así que el motor de J3 tiene que hacer $k$ veces el torque que pide el codo. Se usa la cota conservadora de la Entrega 6 (pinza de 246 g, limón de 200 g, masas en el extremo):

$$
\tau_{balancín}=k\cdot g\,\left|\cos(q_2+q_{3O})\right|\left[m_2\,l_3+(m_p+m_f)(l_3+L_p)\right]
$$

El torque disponible es $22\ \text{kgf·cm}\times5\approx10{,}8$ N·m.

<!-- celda -->

```python
# @title Torque del motor de J3 en todo el espacio de trabajo
g, m2, mp, mf, Lp = 9.81, 0.36264, 0.246, 0.200, 0.190       # SI
L3 = l3 / 1000
T_DISP = 22 * 0.0980665 * 5                                   # 22 kgf·cm × 5  [N·m]
G4_UTIL = (-90.0, -55.0)                                      # zona útil de γ4 [°]

def torque_j3(q2, q3, h=1e-6):
    g4 = q2 + q3 - np.pi/2
    k = abs(cuatro_barras_directo(g4 + h)[0] - cuatro_barras_directo(g4 - h)[0]) / (2*h)
    q3O = cinematica_directa(0, q2, q3)[1]
    t_codo = g * abs(np.cos(q2 + q3O)) * (m2*L3 + (mp + mf)*(L3 + Lp))
    return t_codo, k, k * t_codo

T = np.array([torque_j3(q[1], q[2]) for q in Qw])
G4 = np.degrees(Qw[:, 1] + Qw[:, 2] - np.pi/2)
util = (G4 >= G4_UTIL[0]) & (G4 <= G4_UTIL[1])
i = T[:, 2].argmax()
print(f"Relación k = dq3O/dq3 en el espacio de trabajo: {T[:, 1].min():.2f} a {T[:, 1].max():.2f}")
print(f"Torque disponible en el balancín: {T_DISP:.1f} N·m")
for nombre, (q2, q3) in [("Pose intermedia (q2=60°, q3=-35°)", (60, -35)),
                         ("Brazo hacia el árbol (q2=45°, q3=-30°)", (45, -30)),
                         ("Borde de la zona útil (q2=30°, q3=-30°, γ4=-90°)", (30, -30))]:
    tc, k, tb = torque_j3(*np.radians([q2, q3]))
    print(f"  {nombre:50s} codo {tc:4.2f} N·m × k {k:4.2f} = {tb:5.2f} N·m  -> margen {T_DISP/tb:4.2f}")
print(f"  {'Peor caso del espacio de trabajo':50s} q2 = {np.degrees(Qw[i,1]):.1f}°, q3 = {np.degrees(Qw[i,2]):.1f}°"
      f" (γ4 = {G4[i]:.1f}°)  -> {T[i,2]:.2f} N·m (margen {T_DISP/T[i,2]:.2f})")
print(f"Configuraciones que superan el torque disponible: {100*np.mean(T[:, 2] > T_DISP):.1f} %")
print(f"Zona útil {G4_UTIL[0]:.0f}° <= γ4 <= {G4_UTIL[1]:.0f}°: {100*util.mean():.0f} % del espacio de trabajo, "
      f"torque máximo {T[util, 2].max():.2f} N·m (margen {T_DISP/T[util, 2].max():.2f})")

fig, ax = plt.subplots(figsize=(7, 4.5), dpi=80)
sc = ax.scatter(np.degrees(Qw[:, 1]), np.degrees(Qw[:, 2]), c=T[:, 2], s=3, cmap="magma_r", vmin=0, vmax=27)
ax.scatter(*np.degrees(Qw[T[:, 2] > T_DISP][:, 1:3]).T, s=6, facecolor="none", edgecolor="cyan",
           label="supera 10,8 N·m")
q2l = np.linspace(-25, 135, 2)
for g4l in G4_UTIL:
    ax.plot(q2l, g4l + 90 - q2l, "k--", lw=1)
ax.plot([], [], "k--", lw=1, label="límites de la zona útil (γ4)")
plt.colorbar(sc, label="Torque requerido en el balancín [N·m]")
ax.set(xlabel="q2 [°]", ylabel="q3 [°]", title="Torque de J3 con limón de 200 g (cota conservadora)",
       xlim=(-27, 95), ylim=(-52, 52))
ax.legend(loc="upper right"); ax.grid(alpha=0.3); plt.tight_layout(); plt.show()
```

<!-- celda -->

Resultado (balancín de 90 mm):
- En el espacio de trabajo, k va de 2,2 a 8: crece mucho en los dos extremos del cuatro barras.
- Peor caso: ≈ 26,9 N·m ($q_2\approx24°$, $q_3\approx-35°$, $\gamma_4\approx-100°$), en el extremo inferior del mecanismo.
- ≈ 9,6 % de las configuraciones supera los 10,8 N·m, todas en los extremos del cuatro barras ($\gamma_4<-90°$ o $\gamma_4>-55°$).
- En el robot, J2 y J3 se limitan a la franja medida con el joystick (prueba 17), que el firmware usa como límite de seguridad. El análisis muestra que conviene que esa franja quede dentro de la zona útil $-90°\le\gamma_4\le-55°$: conserva el 72 % del espacio de trabajo y en ella el torque máximo es 10,6 N·m. En las poses de cosecha el margen es mayor: 4,3 N·m con el brazo hacia el árbol (margen 2,5).
- Hombro: 8,0 N·m contra 10,8 N·m disponibles (margen 1,35).
- En la práctica, el brazo cosechó con el limón en la pinza sin perder la posición.

<!-- celda -->

```python
# @title Simulación interactiva: mover el objetivo (x, y, z) y ver la solución
import ipywidgets as widgets

def dibujar(x=0.0, y=450.0, z=250.0):
    sols, motivos = cinematica_inversa(x, y, z)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5))
    ax[0].scatter(np.hypot(W[:, 0], W[:, 1]), W[:, 2], s=1, alpha=0.08, color="royalblue")
    ax[1].scatter(W[:, 1], W[:, 0], s=1, alpha=0.08, color="royalblue")
    r_obj = np.hypot(x, y)
    if sols:
        s = sols[0]; q2, q3, q3O = s["q2"], s["q3"], s["q3O"]
        A = np.array([0, h1]); B = A + l2*np.array([np.cos(q2), np.sin(q2)])
        C = A + l30*np.array([np.cos(np.pi/2 - q3), np.sin(np.pi/2 - q3)])
        th = q2 + q3O
        D = B - l31*np.array([np.cos(th), np.sin(th)]); P = B + l3*np.array([np.cos(th), np.sin(th)])
        for (a, b, c) in [((0, 0), A, "gray"), (A, B, "#2ecc71"), (A, C, "#e74c3c"),
                          (C, D, "#f1c40f"), (D, P, "#3f51b5")]:
            ax[0].plot([a[0], b[0]], [a[1], b[1]], color=c, lw=4)
        ax[1].plot([0, y], [0, x], color="#3f51b5", lw=4)
        txt = (f"q1 = {np.degrees(np.mod(s['q1'], 2*np.pi)):.1f}°   q2 = {np.degrees(q2):.1f}°   "
               f"q3 = {np.degrees(q3):.1f}°   (q3O = {np.degrees(q3O):.1f}°, μ = {np.degrees(s['mu']):.0f}°)")
        col = "green"
    else:
        txt, col = "NO alcanzable: " + motivos[0], "red"
    ax[0].plot(r_obj, z, "x" if not sols else "o", color=col, ms=10, mew=3)
    ax[1].plot(y, x, "x" if not sols else "o", color=col, ms=10, mew=3)
    ax[0].set(xlabel="r [mm]", ylabel="Z [mm]", title="Plano del brazo", aspect="equal")
    ax[1].set(xlabel="Y [mm]", ylabel="X [mm]", title="Vista superior", aspect="equal"); ax[1].invert_xaxis()
    for a in ax: a.grid(alpha=0.3)
    fig.suptitle(txt, color=col); plt.tight_layout(); plt.show()

sl = lambda v, a, b, n: widgets.FloatSlider(value=v, min=a, max=b, step=5, description=n, continuous_update=False)
widgets.interact(dibujar, x=sl(0, -700, 700, "x [mm]"), y=sl(450, -500, 700, "y [mm]"), z=sl(250, -350, 400, "z [mm]"));
```

<!-- celda -->

#### Espacio de trabajo en el robot real

El espacio de trabajo de arriba es el del modelo ideal de las Entregas 3 y 4, con los rangos de diseño. En el robot armado, el brazo tiene juego, J2 gira algo más de lo que mide su encoder y la biela se reimprimió, así que la posición de la punta se calcula con un modelo medido: los ángulos reales del brazo y del antebrazo se ajustaron a 19 poses filmadas (11/11) y a 12 poses medidas con cinta después de la reimpresión (30/11), con 17 mm de error medio en la punta.

La celda siguiente usa ese modelo, con los ángulos en grados del encoder (como el firmware), y descarta las poses estáticas que el robot no puede tomar (no verifica las trayectorias entre ellas): fuera del rango de cada articulación (J1 queda limitada por el mástil), fuera de la franja del cuatro barras medida con el joystick, con J3 sin quedar firme, o con el brazo chocando contra la caja, el mástil o el piso. En naranja se marca, como aproximación, la zona segura de Rodear árbol e Hilera (sección 9): las tareas la aplican al centro del limón según la visión, y acá se dibuja sobre la punta de la pinza. Fuera de la zona donde se calibró el modelo ($q_2$ de 9° a 79°, $q_3$ de 4° a 76°) la posición es una extrapolación. Con los controles de J1, J2 y J3 se mueve el brazo en una vista 3D, una superior y una lateral; la vista 3D se gira con los controles Giro e Inclinación, y el título dice si la pose es válida.

<!-- celda -->

```python
# @title Espacio de trabajo del robot real (modelo calibrado del 30/11, límites medidos)
# Ángulos en grados del encoder, como el firmware. Marco del robot [mm]: origen en el eje de J1 a la altura
# de la tapa, x hacia la derecha, y hacia adelante, z hacia arriba (el piso queda en z = -230).
import numpy as np
import ipywidgets as widgets
import matplotlib.pyplot as plt


def espacio_real():
    """Todo queda adentro de esta función para no pisar las variables del modelo ideal (Q1_LIM, W, ...)."""

    # Modelo de la punta (centro de la pinza), ajustado a 19 poses filmadas (11/11) y a la biela nueva (30/11)
    L2, H_HOMBRO = 350.22, 165.0                   # hombro -> codo; hombro sobre la tapa
    C2 = [120.684234, -1.028798, -0.093438]        # ángulo del brazo: lineal en (q2, q3)
    C3 = [-47.0834788, 1.37310198, -2.31157074, -0.0347613, 0.0276232, 0.01223071]   # antebrazo: cuadrático
    L3, PINZA = 328.58, (174.05, 31.17)            # codo -> muñeca; muñeca -> punta (afuera, arriba)
    Q1_CERO, Q1_ESCALA = 2.8, 90.0 / (86.1 - 2.8)  # J1: 0 real = a la izquierda, 90 real = al frente

    # Límites medidos en el robot
    Q1_LIM, Q2_LIM, Q3_LIM = (3.0, 108.0), (3.0, 80.0), (3.0, 98.5)   # J1 abierta hasta 108° (el mástil)
    FRANJA_ARRIBA = [(0, 0.5), (3.4, 1.05), (5.8, 8.1), (10.6, 10.3), (15.1, 15.4), (21.0, 20.3), (30.4, 32.4),
                     (45.2, 51.9), (55.0, 71.7), (62.0, 79.4), (70.3, 89.5), (79.6, 88.4)]   # (q2, q3 máx), 30/11
    FRANJA_ABAJO = [(50.0, 1.0), (56.1, 18.0), (61.5, 21.1), (70.5, 28.35), (75.6, 34.5), (80.0, 57.5)]  # (q2, q3 mín)
    Q3_MENOS_Q2_MIN, MARGEN_FRANJA = -34.0, 1.0
    CAJA_ALTO, MASTIL, MARGEN = 230.0, (300.0, 240.0, 25.0), 30.0      # caja, mástil (x, y, radio), aire
    # Zona segura de Rodear árbol e Hilera (sección 9): distancia a J1, ángulo hacia adelante y altura sobre el piso
    ZONA_R, ZONA_ANG, ZONA_PISO = (450, 620), (8, 51), (326, 562)
    # (la tarea la aplica al centro del limón según la visión; acá se dibuja sobre la punta, como aproximación)
    ZONA_MEDIDA = ((9.0, 79.0), (4.0, 76.0))      # q2, q3 de las poses de calibración: afuera, el modelo extrapola


    def plano(q2, q3):
        """(q2, q3) -> codo, muñeca y punta en el plano del brazo (r afuera, z arriba) desde el hombro [mm]."""
        q2, q3 = np.asarray(q2, float), np.asarray(q3, float)
        a2 = np.radians(C2[0] + C2[1]*q2 + C2[2]*q3)
        a3 = np.radians(C3[0] + C3[1]*q2 + C3[2]*q3 + C3[3]*q2*q3 + C3[4]*q3**2 + C3[5]*q2**2)
        codo = np.stack([L2*np.cos(a2), L2*np.sin(a2)], -1)
        muneca = codo + L3*np.stack([np.cos(a3), np.sin(a3)], -1)
        return codo, muneca, muneca + np.array(PINZA)


    def al_robot(q1, rz):
        a = np.radians((np.asarray(q1, float) - Q1_CERO) * Q1_ESCALA)
        return np.stack([-rz[..., 0]*np.cos(a), rz[..., 0]*np.sin(a), H_HOMBRO + rz[..., 1]], -1)


    def directa(q1, q2, q3):
        """Grados del encoder -> puntos [pie, hombro, codo, muñeca, punta] en el marco del robot."""
        codo, muneca, punta = plano(q2, q3)
        cero = np.zeros_like(punta)
        pie = al_robot(q1, cero) - np.array([0, 0, H_HOMBRO])
        return [pie] + [al_robot(q1, p) for p in (cero, codo, muneca, punta)]


    def sobre_la_tapa(x, y, m):
        """La tapa es una T: angosta atrás (donde está J1) y ancha adelante."""
        angosta = (-90 - m <= y) & (y <= 80 + m) & (-90 - m <= x) & (x <= 250 + m)
        ancha = (80 - m <= y) & (y <= 310 + m) & (-120 - m <= x) & (x <= 280 + m)
        return angosta | ancha


    def motivos(q1, q2, q3):
        """Vector de motivos de rechazo (cadena vacía = pose válida)."""
        q1, q2, q3 = np.broadcast_arrays(*(np.atleast_1d(np.asarray(v, float)) for v in (q1, q2, q3)))
        m = np.full(q1.shape, "", dtype=object)
        def marcar(cond, texto):
            m[cond & (m == "")] = texto
        for q, (lo, hi), n in ((q1, Q1_LIM, "J1"), (q2, Q2_LIM, "J2"), (q3, Q3_LIM, "J3")):
            marcar((q < lo) | (q > hi), f"{n} fuera de su rango")
        arriba = np.interp(q2, *zip(*FRANJA_ARRIBA))
        abajo = np.where(q2 < FRANJA_ABAJO[0][0], -np.inf, np.interp(q2, *zip(*FRANJA_ABAJO)))
        marcar(q3 > arriba - MARGEN_FRANJA, "fuera de la franja del cuatro barras (arriba)")
        marcar(q3 < abajo + MARGEN_FRANJA, "fuera de la franja del cuatro barras (abajo)")
        marcar(q3 - q2 < Q3_MENOS_Q2_MIN + MARGEN_FRANJA, "J3 no queda firme (q3 - q2)")
        pts = directa(q1, q2, q3)[1:]
        for a, b in zip(pts[:-1], pts[1:]):          # tramos hombro-codo-muñeca-punta
            for t in np.linspace(0, 1, 36):
                x, y, z = np.moveaxis(a + t*(b - a), -1, 0)
                marcar(sobre_la_tapa(x, y, MARGEN) & (z < MARGEN) & (np.hypot(x, y) > 120), "choca con la caja")
                marcar(np.hypot(x - MASTIL[0], y - MASTIL[1]) < MASTIL[2] + MARGEN, "choca con el mástil")
                marcar(z < -CAJA_ALTO + MARGEN, "choca con el piso")
        return m


    def en_zona(P, q1):
        r, ang, piso = np.hypot(P[..., 0], P[..., 1]), (q1 - Q1_CERO)*Q1_ESCALA, P[..., 2] + CAJA_ALTO
        return ((ZONA_R[0] <= r) & (r <= ZONA_R[1]) & (ZONA_ANG[0] <= ang) & (ang <= ZONA_ANG[1])
                & (ZONA_PISO[0] <= piso) & (piso <= ZONA_PISO[1]))


    # Espacio de trabajo: se sortean poses dentro de los rangos de las articulaciones y se quedan las válidas
    rng = np.random.default_rng(1)
    N = 30000
    Q = np.column_stack([rng.uniform(*Q1_LIM, N), rng.uniform(*Q2_LIM, N), rng.uniform(*Q3_LIM, N)])
    M = motivos(*Q.T)
    ok = M == ""
    Qv = Q[ok]
    W = directa(*Qv.T)[-1]
    Z = en_zona(W, Qv[:, 0])
    r_w = np.hypot(W[:, 0], W[:, 1])
    extrapola = ~((ZONA_MEDIDA[0][0] <= Qv[:, 1]) & (Qv[:, 1] <= ZONA_MEDIDA[0][1])
                  & (ZONA_MEDIDA[1][0] <= Qv[:, 2]) & (Qv[:, 2] <= ZONA_MEDIDA[1][1]))

    print(f"Poses válidas: {ok.sum()} de {N} ({100*ok.mean():.0f} %)")
    for texto in sorted(set(M[~ok])):
        print(f"  rechazadas por {texto}: {100*np.mean(M == texto):.1f} %")
    print(f"Válidas fuera de la zona calibrada (el modelo extrapola): {100*extrapola.mean():.0f} %")
    print(f"En las poses válidas, la punta queda de {r_w.min():.0f} a {r_w.max():.0f} mm del eje de J1; "
          f"altura sobre el piso: {W[:, 2].min() + CAJA_ALTO:.0f} a {W[:, 2].max() + CAJA_ALTO:.0f} mm")
    print(f"Dentro de la zona segura de las tareas: {Z.sum()} poses ({100*Z.mean():.0f} % de las válidas)")


    def estado(q1, q2, q3):
        """Puntos del brazo, texto y color para una pose (grados del encoder)."""
        pts = np.array(directa([q1], [q2], [q3]))[:, 0]
        mot = motivos(q1, q2, q3)[0]
        texto = "pose válida (estática)" if not mot else f"NO válida: {mot}"
        (a, b), (c, d) = ZONA_MEDIDA
        if not mot and not (a <= q2 <= b and c <= q3 <= d):
            texto += ", modelo extrapolado"
        if not mot and en_zona(pts[-1], q1):
            texto += ", en la zona segura"
        titulo = (f"q = ({q1:.0f}°, {q2:.0f}°, {q3:.0f}°): punta en ({pts[-1, 0]:.0f}, {pts[-1, 1]:.0f}) mm, "
                  f"{pts[-1, 2] + CAJA_ALTO:.0f} mm sobre el piso — {texto}")
        return pts, titulo, "#137333" if not mot else "#d93025"


    # Mover el brazo con los controles: vista 3D, superior y lateral (matplotlib: plotly dentro de los controles
    # sale en blanco en Colab). La vista 3D se gira con los controles "Giro" e "Inclinación".

    TAPA = ([-90, 250, 250, 280, 280, -120, -120, -90, -90], [-90, -90, 80, 80, 310, 310, 80, 80, -90])
    sub = np.random.default_rng(1).choice(len(W), min(5000, len(W)), replace=False)  # menos puntos: 3D más rápido
    W3, Z3 = W[sub], Z[sub]


    def dibujar_pose(q1=50.0, q2=50.0, q3=45.0, giro=-125.0, inclinacion=22.0):
        pts, titulo, color = estado(q1, q2, q3)
        fig = plt.figure(figsize=(20, 6.5))
        g = fig.add_gridspec(1, 3, width_ratios=[1.5, 1, 1])
        a3 = fig.add_subplot(g[0], projection="3d")
        ax = [fig.add_subplot(g[1]), fig.add_subplot(g[2])]
        a3.scatter(*W3[~Z3].T, s=2, color="royalblue", alpha=0.15)
        a3.scatter(*W3[Z3].T, s=3, color="orange", alpha=0.5)
        for z in (0, -CAJA_ALTO):
            a3.plot(*TAPA, [z] * len(TAPA[0]), color="saddlebrown", lw=1.5)
        a3.plot([MASTIL[0]] * 2, [MASTIL[1]] * 2, [-CAJA_ALTO, 600], color="gray", lw=6)
        a3.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", color=color, lw=5, ms=6)
        a3.set(xlabel="x [mm] (derecha)", ylabel="y [mm] (adelante)", zlabel="z [mm]", title="Vista 3D")
        a3.set_box_aspect(np.ptp(np.vstack([W3, pts]), axis=0))
        a3.view_init(elev=inclinacion, azim=giro)
        ax[0].scatter(W[~Z, 0], W[~Z, 1], s=1, color="royalblue", alpha=0.08)
        ax[0].scatter(W[Z, 0], W[Z, 1], s=2, color="orange", alpha=0.5, label="Zona segura de las tareas")
        ax[0].plot(*TAPA, color="saddlebrown", lw=2, label="Tapa de la caja")
        ax[0].add_patch(plt.Circle(MASTIL[:2], MASTIL[2], color="gray", label="Mástil"))
        ax[0].plot(pts[:, 0], pts[:, 1], "-o", color=color, lw=4, ms=5, label="Brazo")
        ax[0].set(xlabel="x [mm] (derecha)", ylabel="y [mm] (adelante)", title="Vista superior", aspect="equal")
        r = lambda P: np.hypot(P[..., 0], P[..., 1])
        ax[1].scatter(r(W[~Z]), W[~Z, 2] + CAJA_ALTO, s=1, color="royalblue", alpha=0.08)
        ax[1].scatter(r(W[Z]), W[Z, 2] + CAJA_ALTO, s=2, color="orange", alpha=0.5)
        ax[1].axhline(0, color="gray", lw=2, label="Piso")
        ax[1].axhline(CAJA_ALTO, color="saddlebrown", lw=1, ls="--", label="Altura de la tapa")
        ax[1].plot(r(pts), pts[:, 2] + CAJA_ALTO, "-o", color=color, lw=4, ms=5)
        ax[1].set(xlabel="Distancia al eje de J1 [mm]", ylabel="Altura sobre el piso [mm]",
                  title="Vista lateral (plano del brazo)", aspect="equal")
        for a in ax:
            a.grid(alpha=0.3)
            a.legend(loc="best", fontsize=8)
        fig.suptitle(titulo, color=color, fontsize=10)
        plt.tight_layout(); plt.show()


    sl = lambda v, lim, n: widgets.FloatSlider(value=v, min=lim[0], max=lim[1], step=1, description=n,
                                               continuous_update=False)
    widgets.interact(dibujar_pose, q1=sl(50, Q1_LIM, "J1 [°]"), q2=sl(50, Q2_LIM, "J2 [°]"), q3=sl(45, Q3_LIM, "J3 [°]"),
                     giro=sl(-125, (-180, 180), "Giro [°]"), inclinacion=sl(22, (0, 90), "Inclinación [°]"));


espacio_real()
```

<!-- celda -->

Resultado: de 30 000 poses sorteadas dentro de los rangos de las articulaciones, el robot puede tomar ≈ 33 %. La mayoría de las rechazadas salen de la franja del cuatro barras, que es la restricción que más recorta. En las poses válidas, la punta queda de 225 a 720 mm del eje de J1 y de 276 a 811 mm sobre el piso; ≈ 9 % de ellas está fuera de la zona calibrada y es una extrapolación del modelo. La zona segura de las tareas, dibujada sobre la punta, es ≈ 9 % de las poses válidas: es chica porque se limita a la zona donde se midió el ajuste fino del agarre, no porque el brazo no llegue más lejos. No se compara en forma directa con el espacio ideal de las Entregas 3 y 4: aquel mide la muñeca $P_3$ y este la punta de la pinza (174 mm más afuera), y aquel no tenía en cuenta la franja medida ni los choques.

<!-- celda -->

---
## **5. Hardware**

<!-- celda -->

El robot tiene una computadora principal, la Raspberry Pi 5, y dos microcontroladores: un ESP32-S3 para la base y un ESP32-WROOM-32D para el brazo, conectados por ROS 2 (micro-ROS por USB).

<p align="center">
<img src="https://lh3.googleusercontent.com/d/1ispwPl2vsUkrCF3LvlRKFz_b7IFxCvLY=w2401" width="800">
  <br>
  <b>Fig. 7.</b> Diagrama de conexión de las partes del robot.
</p>


#### Actuadores

| | J1 (base) | J2 y J3 (hombro y codo) | Muñeca y pinza |
| :--- | :---: | :---: | :---: |
| Motor | 36GP-555, 160 rpm, 50:1 | 36-555, 58 rpm, 139:1 | 2 × servo RDS3218 |
| Transmisión | Correa GT2 18 → 84 (4,67:1) | Helicoidales dobles 15 → 75 (5:1) | — |
| Driver | IBT-2 (BTS7960) | IBT-2 (BTS7960) | PWM directo del ESP32 (50 Hz) |
| Tensión | 12 V | 12 V | 6 V |

Cambio de motores en J2 y J3. El 5840-31ZY con tornillo sin fin, elegido en la Entrega 6, no levantaba el brazo montado; con un resorte de compensación subía, pero oscilaba. El motor de J1 sí lo levantó puesto en el hombro, así que se pasó a los 36-555 de 58 rpm (22 kgf·cm). Estos motores no se autobloquean: sin corriente, el brazo baja hasta un tope mecánico.

Drivers y alimentación. Los tres motores del brazo usan el IBT-2, que no tiene la caída de ≈ 2,4 V del L298N. Sus habilitaciones están unidas en un pin con resistencia a masa, para que los motores queden apagados mientras el ESP32 arranca. La potencia sale de una LiPo 3S con fusible de 20 A y seta de emergencia.

#### Sensores

| Sensor | Para qué |
| :--- | :--- |
| 3 encoders Hall (brazo) y 2 encoders de rueda | Posición y velocidad de las articulaciones; odometría de la base |
| 3 finales de carrera | Homing del brazo al encender |
| IMU MPU-6500 | Giro de la base y detección de vuelco (no tiene brújula) |
| 3 ultrasonidos HC-SR04 y 3 paragolpes | Frenar antes de chocar o al tocar algo |
| 2 cámaras Pi Camera Module 3 NoIR (separadas 100,3 mm, sincronizadas) | Detectar y localizar limones |
| Lidar TFmini-S (lateral izquierdo, 14 cm del suelo) | Medir la distancia a la maceta para ubicarse junto al árbol |
| GPS UP501 | Solo registra el recorrido (σ ≈ 21 m) |

Avisos sonoros. Un buzzer en la Raspberry Pi suena cuando algo cambia: seta, vuelco o paragolpes, obstáculo a menos de 20 cm, enlace perdido con un ESP32, homing terminado y batería baja.

<!-- celda -->

---
## **6. Control de las articulaciones**

<!-- celda -->

Las tres articulaciones del brazo usan el mismo controlador, que corre en el ESP32 del brazo: un control en cascada (Entrega 6) en el que un lazo de posición P (cada 20 ms) pide una velocidad y un lazo de velocidad PI (cada 10 ms) calcula el PWM. Cambian los parámetros de cada una, porque cada articulación tiene otro motor, otra transmisión y otra carga.

$$
\omega_{ref}=K_{pp}\,(\theta_{ref}-\theta),\qquad
u[k]=u_{ff}+K_p\,e[k]+K_i\,T_s\sum_{j=0}^{k}e[j]
$$

- $u_{ff}$ compensa la zona muerta del motor; la integral tiene anti-windup.
- Las tres siguen el mismo perfil de movimiento (velocidad y aceleración nulas en los extremos), arrancan y terminan juntas, con la velocidad y la aceleración limitadas para no golpear la mecánica ni el árbol.
- Protecciones: límites de ángulo, rechazo de órdenes fuera de la franja del cuatro barras, corte por atasco o encoder sin señal, y homing con finales de carrera al encender.

#### Cada articulación

| | J1 (base) | J2 (hombro) | J3 (codo) |
| :--- | :---: | :---: | :---: |
| Motor y transmisión | 36GP-555 (50:1) y correa 18 → 84 | 36-555 (139:1) y helicoidales 15 → 75 | 36-555 (139:1) y helicoidales 15 → 75 |
| Resolución del encoder | 41,5 cuentas/° | 123,6 cuentas/° | 123,6 cuentas/° |
| Rango | 0 a 133° (118° con el brazo estirado, por el mástil) | 0 a 83° | 0 a 125°, recortado por la franja del cuatro barras |
| Carga | Gira en horizontal: sin peso que sostener | Sostiene todo el brazo | Sostiene el antebrazo y la pinza |
| PI de velocidad | $K_p$ = 0,549, $K_i$ = 4 | Igual que J1 | Igual que J1 |
| Al llegar | Frena: la correa y la reductora la autobloquean | El lazo de posición la sostiene (el motor no se autobloquea) | Igual que J2, con 15 % de compensación de fricción |
| Modelo del motor | Primer orden identificado (E5): $K\approx1{,}6$ rpm/%, $\tau\approx65$ ms, zona muerta 11 a 17 % | Sin modelo: ganancias ajustadas probando en el brazo | Sin modelo: ganancias ajustadas probando en el brazo |

#### Ensayos de cada articulación

Para comparar las tres en las mismas condiciones, la Fig. 8 muestra un mismo movimiento coordinado del brazo montado (prueba 20, 11/11): dos idas y vueltas entre el brazo plegado y estirado, la primera al 75 % de la velocidad máxima y la segunda al 50 %.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/ID_CONTROL=w2400" width="850">
  <br>
  <b>Fig. 8.</b> Ángulo pedido (punteado) y medido por el encoder (rojo) de J1, J2 y J3 en el mismo movimiento coordinado. Fuente: prueba 20, 11/11.
</p>

| Ensayo | J1 (base) | J2 (hombro) | J3 (codo) |
| :--- | :---: | :---: | :---: |
| Error de seguimiento en el movimiento (máximo / 95 % de las muestras) | 1,3° / 0,5° | 2,7° / 1,8° | 2,9° / 1,5° |
| PWM máximo en el movimiento | 28 % | 49 % | 50 % |
| Error al llegar (4 llegadas, máximo) | 0,13° | 0,28° | 0,18° |
| Repetibilidad RP, ISO 9283 (10 ciclos × 5 poses, 10/11) | 0,13° | 0,20° | 0,06° |
| Quieta en una pose | Frenada, sin consumo | Sostiene con error ≤ 0,20° (prueba 19) | Sostiene con error ≤ 0,09° (prueba 19) |
| Ensayo propio | Escalones de ±20° (prueba 12): llega en 1,7 a 1,9 s, sin sobrepico, error ≤ 0,31°; igual con un limón en la pinza; frenada a mano, el PI recupera la velocidad en ≈ 0,8 s | Mapa de gravedad con J3 en distintos ángulos (prueba 19): PWM para subir, bajar y sostener | Mapa de gravedad con J2 en distintos ángulos (prueba 19): PWM para subir, bajar y sostener |

Las tres llegan con menos de 0,3° de error y repiten la pose dentro de 0,2°. J2 y J3 se atrasan más en el recorrido y piden casi el doble de PWM que J1 porque cargan el peso del brazo, y por la misma razón su motor no las frena: el lazo de posición las tiene que sostener. Con el modelo de la punta calibrado con video (11/11), el error de posición de la punta es ≈ 1 cm en promedio.

<!-- celda -->

---
## **7. Visión artificial**

<!-- celda -->

El sistema de visión está documentado en la Entrega 8. En resumen: YOLO26n detecta los limones en la imagen izquierda y la visión estéreo (disparidad SGBM) da su distancia; todo corre en la Raspberry Pi 5. El detector supera el requisito B4 en el conjunto de prueba: P = 0,894 y R = 0,832. En el robot detectó los 3 limones en 20 de 20 imágenes, sin falsos positivos.

Después de la Entrega 8, el detector cambió dos veces:

| Versión | Fecha | Entrenamiento | Prueba | P | R | mAP50 |
| :---: | :---: | :--- | :--- | :---: | :---: | :---: |
| v2 | 28/10 | Roboflow, limones verdes | Conjunto de prueba (Entrega 8) | 0,894 | 0,832 | 0,919 |
| v3 | 07/11 (en la Pi el 12/11) | Limones amarillos: 915 fotos de Roboflow y 30 propias | 20 fotos propias (validación y prueba) | 0,929 | 0,922 | 0,952 |
| v4 | 20/11 (en el robot) | YOLO26n ajustado con Optuna, 640 px, 915 fotos de Roboflow y 30 propias | 10 fotos propias (58 limones, confianza 0,40) | 0,963 | 0,948 | 0,967 |

La v4 es la que corre en el robot. Reemplazó a la v3 porque no marca el falso limón que la v3 veía sobre un panel de metal (en 20 de 20 imágenes, con confianza de 0,61 a 0,66) y porque con un limón real da una confianza de 0,86 a 0,97, contra 0,77 de la v3. A cambio usa el doble de CPU: procesa ≈ 2,5 a 4 imágenes por segundo, contra 4 a 7 de la v3. Falla más con limones chicos (R = 0,667) y oscuros (R = 0,789). Como la prueba tiene pocas fotos, sus métricas son una referencia. Las dos cámaras quedaron sincronizadas por software (el desfase entre la imagen izquierda y la derecha bajó de 41 ms a 0,03 ms) y la profundidad útil se amplió a 0,40–1,15 m.

Calibración cámara–brazo (12/11). Para llevar la posición del limón del sistema de la cámara al del brazo, se llevó un limón en la pinza a varios puntos conocidos y se comparó lo que medía la cámara con lo que daba la cinemática. Con eso, el 13/11 el brazo hizo su primer agarre guiado por la visión. Un primer ajuste fino redujo el error lateral de ±2,4 cm a ±1,6 cm.

Ajuste fino del agarre (03/12). Cada vez que el brazo o el soporte de las cámaras cambia, el ajuste se rehace: el operador centra la pinza sobre un limón real con el joystick de la app, y se guardan los ángulos del brazo y lo que mide la visión de ese limón. Con 9 puntos (45 a 62 cm de J1 y 38 a 50 cm del piso), la corrección quedó constante: 2,1 cm hacia atrás, 2,0 cm a la izquierda y 4,1 cm hacia arriba, con un error típico de ±2,4 cm en profundidad, ±0,7 cm lateral y ±0,9 cm en altura. Todo cumple el requisito B5 (≤ 35 mm) y entra en la pinza, que abre 7 cm.

| Ajuste fino | Puntos | Error típico lateral | Error típico en altura | Error típico en profundidad |
| :---: | :---: | :---: | :---: | :---: |
| 19/11 | — | ±1,6 cm | — | — |
| 03/12 | 9 | ±0,7 cm | ±0,9 cm | ±2,4 cm |

Marcas ArUco (pruebas). En las primeras pruebas se pegó una marca ArUco grande en la maceta para que la cámara ubicara el árbol (≈ 3 cm de error a 1–2 m); con ella se hizo la primera recolección autónoma (13/11). Las tareas actuales ya no la usan: la distancia a la maceta la mide el lidar (sección 8). Las marcas quedaron como herramienta de medición: una pegada al costado de la pinza se vio en 24 poses del brazo y confirmó que la pinza queda horizontal (±2°) y que la altura del modelo es correcta (4 mm).

<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1qDTOLa_P09dWMLSnZ-TmSqhGulJkbPZJ" width="400">
  <br>
  <b>Fig. 9.</b> El limonero de prueba con la marca ArUco en la maceta, usada en las primeras pruebas (ya no se usa).
</p>


<!-- celda -->

---
## **8. Base móvil y navegación**

<!-- celda -->

La base es de tracción diferencial, controlada por el ESP32-S3, y se puede manejar desde el celular con la app Arturito, que envía las órdenes por ROS 2 a través de un puente en la Raspberry Pi. Las protecciones corren en el propio ESP32, así que actúan aunque falle el programa de navegación.
<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1grnCX4Pqna2VqXrWccmtP1bFaSvsvnk8" width="800">
  <br>
  <b>Fig. 10.</b> Sensores de seguridad de la base, vista de arriba.
</p>


| Ensayo de seguridad (prueba 25) | Resultado |
| :--- | :--- |
| Frenado contra una caja a 0,10 y 0,20 m/s | Frena a 20 cm |
| Paragolpes, seta e inclinación mayor a 25° | Detienen el robot |
| Batería debajo de 10,5 V durante 3 s, o debajo de 9,9 V | El puente corta la tarea |
| Datos viejos de un ESP32 (enlace USB caído) | El puente corta la tarea; a los 3 s el buzzer avisa |

<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1I9qQGgpSJLXmh024ahhvEfNzde3BczV3" width="400">
  <br>
  <b>Fig. 11.</b>  El robot frenó solo frente a la caja (vista de arriba).
</p>


<!-- celda -->

#### Dónde estacionar

Una simulación con las medidas reales del brazo, la cámara y el arbolito (prueba 26) mostró que conviene parar con el árbol a 70 cm a la izquierda del brazo. El porcentaje de limones al alcance crece con el número de paradas: 31 % con una, 61 % con dos, 92 % con tres y 100 % con cuatro. Un error de 5 cm al estacionar casi no cambia el resultado; el lidar deja la maceta a 32–34 cm, dentro de esa tolerancia.
<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1i2a_uou7aqVyjswqAIlzQ8HxMURra68u" width="400">
  <br>
  <b>Fig. 12.</b> Porcentaje de limones al alcance según el número de paradas. Fuente: simulación de la prueba 26
</p>


En el robot, la parada se define por el limón: la base se reubica hasta dejar cada limón a 55 cm de J1 (zona de 53 a 58 cm), que es donde se hizo el ajuste fino del agarre.

#### Ubicarse junto al árbol con el lidar

Es el sensor que ubica al robot respecto del árbol en las tres tareas. El lidar TFmini-S (Fig. 13) va en el costado izquierdo de la base, a 14 cm del suelo, 19,1 cm adelante y 13 cm a la izquierda de J1, mirando la maceta. Se alimenta con 5 V y manda la distancia por UART al ESP32 del brazo, que la publica en ROS 2 (`/range/lidar_izq`, 10 Hz). Su lectura es la distancia a la maceta, ≈ 27,3 cm menos que la distancia de J1 al eje del árbol.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1a3DmdURdmgod9me3fkQLhgUD6oyN0kVp=w2400" width="300">
  <br>
  <b>Fig. 13.</b> Lidar TFmini-S, montado en el costado izquierdo de la base para medir la distancia a la maceta.
</p>

- Las tres tareas de cosecha arrancan solo si el lidar lee entre 20 y 60 cm: con más, lo que ve puede no ser la maceta; con menos, la esquina delantera la puede rozar al girar.
- Antes de escanear, la base se corre sola hasta dejar la lectura entre 32 y 34 cm (hasta 2 reintentos). Si no lo logra, escanea igual.

Con esto el robot no necesita buscar el árbol: el operador lo deja al lado de la primera maceta y el lidar corrige la distancia en cada parada.


<!-- celda -->

---
## **9. Integración y misión**

<!-- celda -->

La Raspberry Pi 5 corre la visión y la misión en ROS 2 Jazzy y envía las órdenes a las dos ESP32 por micro-ROS. Desde el 20/11, la cosecha se maneja con la app Arturito en el celular, que se conecta a un puente (un servidor FastAPI en la Pi). El puente corre las tareas de cosecha y habla con los ESP32 por ROS 2; la app solo elige la tarea, muestra la cámara y el estado, y mantiene el mando vivo: si la app deja de responder 3 s, el puente frena el robot. Por eso el celular va en la misma red Wi-Fi que la Pi (por Internet, la demora cortaba el mando).

| Modo de la app | Para qué |
| :--- | :--- |
| Manual | Base, brazo y pinza con joysticks; homing del brazo; "Brazo al reposo" para destrabarlo |
| Recolector estático | Cosechar desde una parada junto al árbol |
| Rodear árbol | Cosechar en 4 paradas alrededor del árbol |
| Hilera | Cosechar una hilera de 1, 2 o 3 árboles |

Antes de cualquier tarea: homing del brazo, base armada, visión con profundidad y el robot con el lidar mirando la maceta (sección 8). La Fig. 14 resume las tres tareas vistas de arriba.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/16rmx1XkmHYOzSyvLLxJ1Gf_vFK3vfAMs=w2400" width="900">
  <br>
  <b>Fig. 14.</b> Las tres tareas de cosecha vistas de arriba, con el lidar midiendo la distancia a la maceta (esquema sin escala).
</p>

#### Tarea 1: Recolector estático

Es la tarea básica: el robot cosecha todo lo que ve desde el costado del árbol donde lo dejó el operador.

1. Se corre con el lidar hasta quedar a 32–34 cm de la maceta.
2. Escanea con la base quieta durante al menos 8 s (≈ 20 imágenes). Se queda con los limones que tienen profundidad en el 60 % de las imágenes y guarda sus posiciones en el marco de la odometría, para que sigan valiendo después de mover la base.
3. Para cada limón, primero los que ya están en la zona de agarre y después el más cercano:
   - Se reubica, si hace falta, para dejar el punto de agarre a 55 cm de J1 (con giros y tramos rectos cortos; la marcha atrás es corta y lenta porque atrás no hay sensores).
   - Lo mide otra vez desde ahí. Si no lo ve (se cayó o quedó tapado), lo saltea. Si quedó fuera de la zona, se reubica hasta 2 veces más.
   - Lo agarra y lo deja en la canasta (ver "Cosecha de un limón" más abajo).
   - Verifica: si el limón sigue en el árbol, lo intenta una vez más y después sigue con otro.
4. Al terminar, lleva el brazo al reposo y vuelve al punto de partida.

#### Tarea 2: Rodear árbol

Según la simulación de alcance (prueba 26), desde un solo lado se alcanza ≈ 31 % del arbolito y con 4 paradas cada 90° alrededor, el 100 %. En la app se eligen de 1 a 4 paradas; en esta tarea el robot va de una parada a la siguiente en arco alrededor del árbol (radio constante, menos giros en el lugar) y en cada parada:

1. Corrige la distancia a la maceta con el lidar.
2. Escanea 8 s.
3. Cosecha como el Recolector, pero solo los limones que están en la zona segura: entre 45 y 62 cm de J1, entre 8° y 51° hacia adelante de J1 y entre 32,6 y 56,2 cm del piso, que es la zona donde se hizo el ajuste fino. Saltea los que están a más de 85 cm de J1 y los que quedan del otro lado del tronco (la pinza no lo puede atravesar).
4. Si encuentra un obstáculo a menos de 35 cm al frente, espera 5 s; si sigue, lo esquiva.

Después de la cuarta parada vuelve al punto de partida.

#### Tarea 3: Hilera

Es la tarea más parecida al trabajo en un huerto: el robot recorre una hilera de 1, 2 o 3 limoneros con los troncos separados 80 cm, con los árboles a su izquierda. Arranca con el lidar frente al medio de la primera maceta y en cada árbol:

1. Corrige la distancia con el lidar y escanea dos veces: la segunda, 20 cm más adelante, porque desde un solo punto las hojas tapaban limones. Un mismo limón visto en los dos escaneos (a menos de 6 cm) cuenta una vez.
2. Cosecha como en Rodear árbol, con la misma zona segura, y solo los limones que están a menos de 30 cm del tronco a lo largo de la hilera (los demás son del árbol vecino).
3. Va al árbol siguiente por la línea de la hilera, que fija con la posición del primer árbol medida con el lidar. Para 20 cm antes, avanza de a 5 cm hasta que el lidar ve la maceta y se pone frente a su centro. Si la pierde al corregir, retrocede 15 cm y la busca otra vez.

Al terminar el último árbol vuelve al inicio por la derecha de la hilera (necesita ≈ 1,4 m libres de ese lado).

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/ID_FIG15=w2400" width="500">
  <br>
  <b>Fig. 15.</b> Hilera de dos arbolitos afuera: el robot cosecha en el segundo árbol (fotograma de un video de la prueba).
</p>

| | Recolector estático | Rodear árbol | Hilera |
| :--- | :---: | :---: | :---: |
| Árboles | 1 | 1 | 1 a 3 |
| Paradas por árbol | 1 (con reubicaciones) | 1 a 4, cada 90° | 1, con dos escaneos |
| Lidar | Al empezar | En cada parada | En cada árbol, con búsqueda de la maceta |
| Limones que cosecha | Todos los detectados de forma estable | Los de la zona segura | Los de la zona segura y de su árbol |
| Vuelta al inicio | Desandando el camino | Desde la última parada | Por la derecha de la hilera |
| Probado en el robot | 3 de 3 (23/11) | 3 de 3 (1/12) | 2 de 2 en el árbol 1 (2/12) |

#### Cosecha de un limón

La cámara mide dónde está el limón → J1 gira y el brazo va frente al limón, con la pinza abierta y horizontal → entra de frente en pasos de 2,5 cm → espera a que las tres articulaciones estén firmes y cierra la pinza → tira 2 cm y la muñeca gira → J1 arrastra la rama y el brazo sale → se pliega y gira hasta la canasta → suelta el limón.

El 18/11 un ciclo tardaba ≈ 34 s; con el brazo reimpreso y los movimientos a media velocidad (para no golpear el árbol con el limón en la pinza) tardó 49 s el 30/11 y ≈ 58 s el 1/12. Entre el 1/12 y el 2/12 se probó entrar desde abajo (la pinza sube vertical hasta el limón para esquivar las ramas de arriba), pero con limones a menos de 55 cm de J1 no había lugar para hacerlo y se volvió a la entrada de frente.

Para que la tarea no se corte:
- Un movimiento que el firmware corta porque el encoder no avanza ("sin cuentas") se repite desde donde quedó, hasta 3 veces.
- Si falla un agarre, el brazo vuelve solo a la canasta (si tiene algo) o al reposo.
- El puente corta el brazo si J1 aprieta su final de carrera con el encoder a más de 6°, fuera del homing y del joystick (señal de que la correa saltó).
- Criterio: es mejor saltear un limón que intentar un agarre dudoso.

<p align="center">
  <img src="https://drive.google.com/uc?export=view&id=1WjBSgnkV7vlQwe2r6V6z-dsZfu6cfvUB" width="800">
  <br>
  <b>Fig. 16.</b> Pasos de la cosecha de un limón.
</p>

<!-- celda -->

---
## **10. Resultados**

<!-- celda -->

#### Ensayos de integración

| Fecha | Ensayo | Resultado |
| :---: | :--- | :--- |
| 13/11 | Primer agarre automático guiado por la visión | Logrado |
| 13/11 | Primera recolección autónoma completa con marcas en la maceta | Logrado, en 95 s |
| 18/11 | Primera cosecha de varios limones, con canasta | 2 de 3 limones, ≈ 34 s cada uno; el tercero estaba en el borde de la imagen y el brazo se recuperó solo. Soltar en la canasta y volver tarda menos de 30 s |
| 19/11 | Ajuste fino del centrado | Error lateral de ±2,4 cm → ±1,6 cm |
| 23/11 | Recolector estático que se reubica | 3 de 3; además, 4 tareas de 1 limón seguidas, todas en la canasta |
| 25/11 | Recolector estático con 3 limones | 2 de 3: J1 se trabó en la canasta con la batería a 10,8 V |
| 26/11 | Recolector estático con el lidar | 2 de 4, los dos al segundo intento; 2 no se vieron al medir. Ese día la pinza se enganchó en ramas y saltó la correa de J1; más tarde el brazo se rompió |
| 30/11 | Rodear árbol con el brazo reimpreso | 4 paradas, 2 limones en la canasta y vuelta al inicio; salteó 2 limones bajos, fuera de alcance |
| 01/12 | Rodear árbol | 3 de 3 en 4 paradas, sin cortes del brazo (2 al segundo intento: una rama frenó la pinza y un limón se cayó) |
| 01/12 | Recolector estático completo | Funcionó con todo lo nuevo |
| 02/12 | Recolector estático con el ajuste fino nuevo | 1 de 1 |
| 02/12 | Hilera | 2 de 2 en el árbol 1 (con los dos escaneos por árbol) |
| 03/12 | Hilera y Recolector estático con el ajuste fino de 9 puntos | Funcionaron (sin contar intentos) |

Los limones del centro de la imagen se cosechan mejor que los del borde: en el borde izquierdo está la zona ciega del estéreo y el error de calibración crece lejos del centro. Por eso el robot se reubica hasta dejar cada limón a 55 cm de J1, en la zona donde se hizo el ajuste fino.

Las fallas que quedan son del agarre (limones empujados o que se caen, ramas que frenan la pinza), de la visión (hojas delante del limón que le ganan a la profundidad), de la mecánica (la correa de J1) y del software y la electrónica (cortes de la sesión micro-ROS de la base, cuelgues del puente y de la visión en la Pi).



#### Intentos de cosecha contados

| Fecha | Tarea | Limones intentados | En la canasta | Causa de las fallas |
| :---: | :--- | :---: | :---: | :--- |
| 18/11 | Cosecha de 3 limones | 3 | 2 | Limón en el borde de la imagen (el brazo se recuperó solo) |
| 23/11 | Recolector estático | 3 | 3 | — |
| 25/11 | Recolector estático | 3 | 2 | J1 trabada en la canasta (batería a 10,8 V) |
| 26/11 | Recolector estático con el lidar | 4 | 2 | 2 limones no se vieron al medir |
| 01/12 | Rodear árbol | 3 | 3 | — |
| 02/12 | Recolector estático | 1 | 1 | — |
| 02/12 | Hilera (árbol 1) | 2 | 2 | — |
| | Total | 19 | 15 (79 %) | |

No se cuentan las corridas del 30/11 (2 limones en la canasta, sin el total de intentos) ni las del 3/12 (sin contar). El ciclo por limón se midió el 18/11: ≈ 34 s.

<!-- celda -->

---
## **11. Cumplimiento de objetivos**

<!-- celda -->

| Requisito | Criterio | Logrado | ¿Cumple? |
| :--- | :--- | :--- | :---: |
| B4 · Detección | P y R ≥ 0,80 | v2 (Entrega 8): P = 0,894, R = 0,832; v4 (en el robot): P = 0,963, R = 0,948 con 10 fotos propias | Sí |
| B5 · Localización | Error ≤ 35 mm | Máximo de 17 mm en 6 puntos medidos en el laboratorio; con el ajuste de 9 puntos, error típico de ±7 mm lateral, ±9 mm en altura y ±24 mm en profundidad | Sí |
| Zona de trabajo | Esfera de Ø 300 mm al alcance (E2) | Alcance de hasta 660 mm; 100 % de los limones con 4 paradas (simulado) | Sí |
| Control de posición | Sin sobrepico, t ≤ 2 s, error ≤ 0,5° (Entrega 6) | J1: 0 %, 1,7 s, 0,3° | Sí |
| Seguridad de la base | Detenerse ante obstáculos | Frena a 20 cm; paragolpes, seta y vuelco | Sí |
| Cosecha autónoma | Detectar, agarrar, desprender y depositar | 3 de 3 en Recolector estático (23/11) y en Rodear árbol (1/12); 2 de 2 en Hilera (2/12) | Sí |
| Navegación | Encontrar el árbol y rodearlo | Rodea el árbol en 4 paradas corrigiendo con el lidar; en la Hilera, probado en el primer árbol (la hilera completa queda por probar). El operador lo deja junto al primer árbol | Parcial |
| Clasificación por tamaño | Separar por tamaño | No implementada | No |

<!-- celda -->

---
## **12. Limitaciones encontradas**

<!-- celda -->

#### Problemas principales

| Problema | Solución |
| :--- | :--- |
| El cuatro barras con balancín de 40 mm se trababa (no era Grashof) | Balancín alargado a 60 mm (Entrega 7) y a 90 mm (diseño final) |
| El 5840 con sinfín no levantaba el brazo; con resorte oscilaba | Motores 36-555 con engranajes 5:1 |
| El L298N pierde ≈ 2,4 V | IBT-2 en todos los motores |
| La polea de J1 tenía 84 dientes y no 90 (error del 7 %) | Corrección de la cuenta de grados |
| Se rompió el eje de J1 y había juego en los engranajes | Eje nuevo en J1 y engranajes helicoidales dobles en J2 y J3 (10/11) |
| El servo MG996R de la pinza vibraba y no sostenía el limón al tirar de la rama | Servo RDS3218, más fuerte (18/11) |
| La pinza se enganchaba en las ramas al ir a la canasta y la correa de J1 saltaba | El brazo se pliega antes de girar a la canasta; el puente corta el brazo si J1 aprieta su final de carrera fuera del homing |
| El brazo se rompió (26/11) | Biela reimpresa; franja, modelo de la punta y ajuste fino medidos de nuevo (30/11) |
| La entrada desde abajo pasaba de largo y no servía cerca de J1 | Vuelta a la entrada de frente, en pasos de 2,5 cm (02/12) |
| El soporte de las cámaras se corrió y la pinza llegaba corrida | Soporte fijado y ajuste fino rehecho con 9 puntos (03/12) |
| Desde una parada, las hojas tapaban limones | Dos escaneos por árbol en la Hilera |
| La sesión micro-ROS de la base se corta cuando se mueve el brazo; el puente y la visión se cuelgan a veces | Un vigilante en la Pi relanza los agentes micro-ROS caídos y anota los cortes; causa sin resolver |

#### Lecciones

- Probar cada pieza sola antes de juntarla: cuando algo fallaba al integrar, se sabía dónde buscar.
- Cambiar un solo elemento por vez al buscar una falla.
- Que funcione en vacío no garantiza que funcione con carga: el 5840 se veía bien en el banco y no sirvió en el brazo.
- Las protecciones van en el microcontrolador, para que actúen aunque falle el programa de alto nivel.
- Cualquier cambio en la mecánica (una pieza reimpresa, el soporte de las cámaras) obliga a rehacer la calibración del agarre: conviene que rehacerla sea rápido (con la app, 9 puntos en una mañana).
- Es mejor saltear un limón dudoso que arriesgar el brazo o cortar la tarea.

#### Limitaciones

| Limitación | Efecto |
| :--- | :--- |
| Cámaras NoIR sin filtro infrarrojo | Al sol los colores se corren y el detector podría fallar (todavía sin probar afuera) |
| Escaneo con la base quieta | 8 s por parada, más el tiempo de reubicarse |
| Limones en el borde de la imagen | Se cosechan peor; por eso el robot se reubica |
| Una hoja delante del limón | La profundidad mide la hoja y el agarre queda corto |
| Alcance angosto (45 a 62 cm de J1) | La base se reubica seguido; limones fuera de la zona segura se saltean |
| Moverse entre paradas por odometría | El error se acumula; el lidar lo corrige en cada parada, pero solo en distancia a la maceta |
| El robot no busca el primer árbol | El operador lo deja junto a la primera maceta |
| Una sola clase (`limon`) | No distingue maduro de verde |
| Sin sensor de fuerza en la pinza | La fuerza de cierre se fija por posición del servo |
| J2 sin modelo identificado con carga | Las ganancias se ajustaron probando |
| El brazo no se autobloquea | Sin corriente, baja hasta su tope |
| GPS solo como registro | No se usa para navegar |

#### Mejoras previstas

| Mejora | Para qué |
| :--- | :--- |
| Sensor de corriente en el servo de la pinza | Saber si el limón quedó agarrado (la corriente sube al apretarlo) y limitar la fuerza de cierre, en lugar de fijarla solo por la posición del servo |

El sensor elegido es un módulo ACS712 de 5 A (efecto Hall, 185 mV/A, Fig. 17), en serie con la alimentación de 6 V del servo de la pinza y leído por un ADC del ESP32 del brazo.

<p align="center">
  <img src="https://lh3.googleusercontent.com/d/1_tnhyEG36qS67TpDTfPQbMdHfwahfrSL=w2400" width="300">
  <br>
  <b>Fig. 17.</b> Módulo sensor de corriente ACS712 de 5 A previsto para el servo de la pinza.
</p>

<!-- celda -->

---
## **13. Videos**

<!-- celda -->


Cosecha autónoma con la app, lista de reproducción "Entrega 9 Robótica 1" (por ahora, el modo Hilera; se suman los videos de las otras tareas):

[![Cosecha autónoma](https://img.youtube.com/vi/-SlHta1B4U8/hqdefault.jpg)](https://www.youtube.com/playlist?list=PLfR0IEEcg7ws)

Sistema de visión (Entrega 8):

[![Visión](https://img.youtube.com/vi/bvTBD7E0DD0/hqdefault.jpg)](https://youtu.be/bvTBD7E0DD0)

Otros videos del proyecto, en orden de entrega:

| Entrega | Video |
| :---: | :--- |
| 5 | [Rampa sin carga, motor base](https://youtu.be/OZjjWf5ewQA) |
| 5 | [Rampa con carga, motor base](https://youtu.be/ROGtw1KI-i8) |
| 5 | [Resultados de la prueba en lazo abierto](https://youtu.be/p8SSlHjaULA) |
| 6 | [Lazo cerrado de J1 (base)](https://youtu.be/VCHOl4hgZ3g) |
| 6 | [Lazo cerrado de J3 (codo, motor anterior)](https://youtu.be/rtzFyMSvHHg) |
| 7 | [Lista de reproducción de lazo abierto](https://www.youtube.com/playlist?list=PLWtzqMv9awVo) |
| 7 | [Lista de reproducción de lazo cerrado](https://www.youtube.com/playlist?list=PLQCLakFxinI0) |
| 7 | [Simulación en Gazebo](https://youtu.be/1bYreQDusFI) |
| 8 | [Demo del sistema de visión](https://youtu.be/bvTBD7E0DD0) |
| 9 | [Lista de reproducción de la cosecha autónoma](https://www.youtube.com/playlist?list=PLfR0IEEcg7ws) |


<!-- celda -->

---
## **14. Referencias**

<!-- celda -->

[1] D. Font, T. Pallejà, M. Tresanchez, D. Runcan, J. Moreno, D. Martínez, M. Teixidó y J. Palacín, "A Proposal for Automatic Fruit Harvesting by Combining a Low Cost Stereovision Camera and a Robotic Arm", *Sensors*, vol. 14, n.º 7, pp. 11557–11579, 2014. DOI: [10.3390/s140711557](https://doi.org/10.3390/s140711557).

[2] C. Han, J. Lv, C. Dong, J. Li, Y. Luo, W. Wu y M. A. Abdeen, "Classification, Advanced Technologies, and Typical Applications of End-Effector for Fruit and Vegetable Picking Robots", *Agriculture*, vol. 14, art. 1310, 2024. DOI: [10.3390/agriculture14081310](https://doi.org/10.3390/agriculture14081310).

[3] M. Ghonimy y N. F. Abdel-Baky, "Robotic Fruit Harvesting Systems: Integration of Perception, Manipulation, and Detachment for Autonomous Harvesting", *Agronomy*, vol. 16, art. 1127, 2026. DOI: [10.3390/agronomy16121127](https://doi.org/10.3390/agronomy16121127).

[4] T. Nguyen, H. Nguyen, T. Ngo *et al.*, "Design and implementation of a field robot using a parallelogram mechanism", *Science Progress*, vol. 107, n.º 4, 2024. DOI: [10.1177/00368504241291124](https://doi.org/10.1177/00368504241291124).

[5] D. Schütz y J. H. Hepworth, "uArm Swift simulation and control", *MATEC Web of Conferences*, vol. 406, art. 04014, 2024. DOI: [10.1051/matecconf/202440604014](https://doi.org/10.1051/matecconf/202440604014).

[6] Y. Tao, F. Chen y H. Xiong, "Kinematics and Workspace of a 4-DOF Hybrid Palletizing Robot", *Advances in Mechanical Engineering*, vol. 6, art. 125973, 2014. DOI: [10.1155/2014/125973](https://doi.org/10.1155/2014/125973).

[7] A. Wang, X. Tang, Y. Zeng, L. Zou, F. Bai y C. Chen, "Carbon Fiber-Reinforced PLA Composite for Fused Deposition Modeling 3D Printing", *Polymers*, vol. 16, n.º 15, art. 2135, 2024. DOI: [10.3390/polym16152135](https://doi.org/10.3390/polym16152135).

[8] D. Lee y G.-Y. Wu, "Parameters Affecting the Mechanical Properties of Three-Dimensional (3D) Printed Carbon Fiber-Reinforced Polylactide Composites", *Polymers*, vol. 12, n.º 11, art. 2456, 2020. DOI: [10.3390/polym12112456](https://doi.org/10.3390/polym12112456).

[9] Y. Tang, M. Chen, C. Wang, L. Luo, J. Li, G. Lian y X. Zou, "Recognition and Localization Methods for Vision-Based Fruit Picking Robots: A Review", *Frontiers in Plant Science*, vol. 11, art. 510, 2020. DOI: [10.3389/fpls.2020.00510](https://doi.org/10.3389/fpls.2020.00510).

[10] G. Li, X. Huang, J. Ai, Z. Yi y W. Xie, "Lemon-YOLO: An efficient object detection method for lemons in the natural environment", *IET Image Processing*, vol. 15, n.º 9, pp. 1998–2009, 2021. DOI: [10.1049/ipr2.12171](https://doi.org/10.1049/ipr2.12171).

[11] L. Zhang, Q. Hao, Y. Mao, J. Su y J. Cao, "Beyond Trade-Off: An Optimized Binocular Stereo Vision Based Depth Estimation Algorithm for Designing Harvesting Robot in Orchards", *Agriculture*, vol. 13, n.º 6, art. 1117, 2023. DOI: [10.3390/agriculture13061117](https://doi.org/10.3390/agriculture13061117).

[12] A. Barrientos, L. F. Peñín, C. Balaguer y R. Aracil, *Fundamentos de Robótica*, 2.ª ed. Madrid: McGraw-Hill, 2007.

[13] Ultralytics, "Ultralytics YOLO Docs", documentación en línea. Disponible en: [docs.ultralytics.com](https://docs.ultralytics.com).

[14] Infineon Technologies, *BTS7960 High Current PN Half Bridge NovalithIC™*, hoja de datos.

[15] KUKA, "KR 40 PA", ficha técnica del robot de paletizado (4 ejes, carga de 40 kg, alcance de 2091 mm). Disponible en: [kuka.com/kr-40-pa](https://www.kuka.com/en-de/products/robot-systems/industrial-robots/kr-40-pa).

<!-- celda -->

---
### **Carpeta del proyecto**

Toda la documentación del trabajo está en la carpeta del grupo: [TPF R1 Grupo 2](https://drive.google.com/drive/folders/1d2jONLnkB8FMkP2iqF4ia4UeQ2jRpffz). Los cuadernos de cada entrega están enlazados en la sección 2. Además:

| Material | Dónde |
| :--- | :--- |
| Inventario de componentes (R1 brazo, R2 base) | [Componentes para R1 y R2.xlsx](https://docs.google.com/spreadsheets/d/1tvuoa5PfbBU8Nq6WMI5WTMSUcbylCu4B) |
| Modelos CAD del brazo y la pinza | [Entrega 7 / Archivos CAD](https://drive.google.com/drive/folders/1TvuOZCCDWd-Vr7tZ5ERcUHZHdwFS0uEV) |
| Fotos y masas de las piezas impresas | [Entrega 7 / Partes_del_brazo](https://drive.google.com/drive/folders/1S2MCoIUFEIwuljW_yfgIROcmnD8PGRj5) |
| Diagramas (draw.io) | [Entrega 7 / Diagramas](https://drive.google.com/drive/folders/1b5KBncw1IVON0fuuQUKkF9hGZ209MBhq), [Entrega 8 / Diagramas](https://drive.google.com/drive/folders/1rZXSnH9D1TjVFLmku2nJ-R1DjohYaTB1) |
| Evidencias de los ensayos | [Entrega 6 / Evidencias](https://drive.google.com/drive/folders/1xnEYfcM9OzB4QMwncIMo6MDy7kslp1yV), [Entrega 8 / Evidencias](https://drive.google.com/drive/folders/1d_06ZqwxX5tJd5W0p7k9LIcBL1lm7uLg) |
| Fotos de la estación y del trabajo grupal | [Fotos_estacion](https://drive.google.com/drive/folders/1BkFTJVSdi3Jaza0RqodHocV-pUFHl70t), [Fotos_evidencia_trabajo_grupal](https://drive.google.com/drive/folders/1otBZy0NZzsguFPUHSrg9mzYtPLj2VNxX) |
| Detector YOLO entrenado (modelo v2) | [Entrega 8 / arturito_v2](https://drive.google.com/drive/folders/1QHR6vunquuwVmMGPuykyISp97GSuSqBQ) |
| Artículos de referencia | [Entrega 2](https://drive.google.com/drive/folders/1CemW6M9uVlnush-NW-aNxqBAtxLmh8na), [Entrega 3](https://drive.google.com/drive/folders/1OfcjOq33trw2ycm-_GVst6A8BMZkcm4x), [Entrega 4](https://drive.google.com/drive/folders/1ApLka2aV1XTqaK12yKeoFQCKeKmQmdCd) |
| Imágenes de este informe | [Entrega 9 / Imagenes](https://drive.google.com/drive/folders/1g7FdWtfB4WeCGZGDOytXp-PL3Jb_E2Xl) |

