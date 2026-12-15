"""Copia las fotos elegidas a docs/manual/figuras (achicadas) y escribe capitulos/fotos_<cap>.tex."""
import pathlib
from PIL import Image, ImageOps
D = pathlib.Path('/home/hecvelaz/Documentos/recolector_de_frutas/docs'); H = pathlib.Path.home()
R1, R2 = D / 'TPF R1', D / 'TPF R2'
FIG, CAP = D / 'manual/figuras', D / 'manual/capitulos'
G = {
 'mecanica': [
  (R1/'Entrega 9/Imagenes/Fig04.png', 'g_cad_brazo', 'CAD del brazo sobre la base.'),
  (R1/'Entrega 9/Imagenes/Fig05.png', 'g_cad_pinza', 'CAD de la pinza con la muñeca.'),
  (R1/'Entrega 7/Imagenes/Fig18a_piezas_impresas.jpg', 'g_piezas_impresas', 'Piezas del brazo impresas en 3D, con su peso.'),
  (R1/'Entrega 7/Imagenes/Fig17b_impresora_elegoo_neptune4.png', 'g_impresora', 'La impresora Elegoo Neptune 4 con la que se imprimió el brazo.'),
  (R1/'Entrega 7/Imagenes/Fig18c_taller.jpg', 'g_taller', 'Armado del brazo en el taller.'),
  (R1/'Entrega 7/Imagenes/Fig18b_motor_j1_pesado.jpg', 'g_motor_j1_peso', 'Motor de J1 en la balanza.'),
  (R1/'Entrega 7/Imagenes/Fig19b.jpeg', 'g_montaje_b', 'Montaje del brazo (1).'),
  (R1/'Entrega 7/Imagenes/Fig19c.jpeg', 'g_montaje_c', 'Montaje del brazo sobre la base (2).'),
  (R1/'Entrega 7/Imagenes/Fig22_equipo_montaje.jpg', 'g_equipo_montaje', 'El equipo montando el brazo en la base.'),
  (R1/'Entrega 7/Imagenes/Fig1_robot_completo.jpg', 'g_robot_completo', 'El robot completo con un limón en la pinza.'),
  (H/'Imágenes/brazo/IMG_20261105_125052_1.jpg', 'g_brazo_armado1', 'Brazo armado sobre la base (5/11).'),
  (H/'Imágenes/brazo/IMG_20261105_125504.jpg', 'g_brazo_armado2', 'Brazo armado, con la electrónica a la vista (5/11).'),
  (H/'Imágenes/brazo/imagen_lateral_inicial_0grados.jpeg', 'g_brazo_lateral0', 'Vista lateral con el mástil de las cámaras.'),
  (H/'Imágenes/brazo/marcas_a_poner.jpg', 'g_brazo_marcas', 'Articulaciones del brazo: hombro, codo y muñeca.'),
  (H/'Imágenes/brazo/Pos_canasta.jpeg', 'g_pos_canasta', 'Brazo en la canasta (pose plegada).'),
  (D/'fotos/IMG_20261130_193240.jpg', 'g_biela_nueva', 'Brazo reimpreso con la biela nueva (30/11), frente al limonero.'),
  (D/'fotos/IMG-20261130-WA0029.jpg', 'g_largos_brazo', 'Largos del brazo: 35~cm el brazo y 32,8~cm el antebrazo.'),
  (H/'Imágenes/brazo/vista_frontal.jpeg', 'g_vista_frontal', 'Medidas: vista de frente (base de 40~cm, 23~cm de alto).'),
  (H/'Imágenes/brazo/vista_lateral.jpeg', 'g_vista_lateral', 'Medidas: vista lateral.'),
  (H/'Imágenes/brazo/vista_superior.jpeg', 'g_vista_superior', 'Medidas: vista de arriba.'),
  (H/'Imágenes/brazo/tapa.jpeg', 'g_tapa', 'Plano de la tapa: caja del recolector y agujero de J1.'),
  (D/'fotos/motor_j1/CERO/vista_frontal_cero_j1.jpeg', 'g_cero_j1_frente', 'Cero de J1, de frente.'),
  (D/'fotos/motor_j1/CERO/vista_lateral_cero_j1.jpeg', 'g_cero_j1_lado', 'Cero de J1, de costado.'),
  (D/'fotos/brazo_motor_j2_20261003.jpeg', 'g_motor_j2', 'Motor de J2 (3/10).'),
  (D/'fotos/brazo_motor_j3_20261003.jpeg', 'g_motor_j3', 'Motor de J3 (3/10).'),
  (R2/'Entrega 2/Evidencias/Imágenes/Imagen cad preliminar_.jpg', 'g_cad_preliminar', 'CAD preliminar del robot.'),
  (R2/'Entrega 2/Evidencias/Imágenes/foto pintando 2.jpg', 'g_pintando', 'Pintando la base.'),
  (R2/'Entrega 3/Imágenes/Base_Motor.jpg', 'g_base_motor', 'Motor de tracción en su soporte.'),
  (R2/'Entrega 3/Imágenes/distribucion interna con bateria.jpg', 'g_interior_bateria', 'Distribución interna de la base con la batería.'),
  (R2/'Entrega 3/Imágenes/Robot_Derecha.jpg', 'g_base_derecha', 'La base terminada, lado derecho.'),
  (R2/'Entrega 3/Imágenes/Rueda.jpg', 'g_rueda_montada', 'Rueda de tracción montada.'),
 ],
 'potencia': [
  (D/'fotos/llaves/hongo.jpeg', 'g_seta_bloques', 'Bloques NC de la seta en la madera.'),
  (D/'fotos/llaves/WhatsApp Image 2026-10-10 at 10.01.35.jpeg', 'g_seta_montada', 'Seta montada: bloque AdvanCon.'),
  (D/'fotos/llaves/selector.jpeg', 'g_selector_bloque', 'Bloque del selector WEG.'),
  (D/'fotos/llaves/WhatsApp Image 2026-10-10 at 10.02.07.jpeg', 'g_selector_montado', 'Selector montado junto al motor.'),
  (D/'fotos/conectores/xt60.jpeg', 'g_xt60', 'Cable con XT60.'),
  (D/'fotos/bateria 1/IMG-20260924-WA0027.jpg', 'g_bateria_10s', 'La batería 10S (36~V), guardada.'),
  (R2/'Entrega 4/Imágenes/Fig20 Indicador.png', 'g_indicador', 'Indicador de barras de la LiPo.'),
  (R2/'Entrega 4/Imágenes/termica_chint_c10.jpg', 'g_termica', 'Térmica CHINT C10 (reemplazada por el selector).'),
 ],
 'placas': [
  (R1/'Entrega 6/Imagenes/fig1.png', 'g_36gp555', 'Motor 36GP-555 con encoder Hall (J1, J2 y J3).'),
  (R1/'Entrega 6/Imagenes/fig9.png', 'g_encoder_optico', 'Encoder óptico 38S6G5 de 1000 PPR (J2 y J3 en la E6).'),
  (D/'fotos/TFmini-S lidar/WhatsApp Image 2026-11-25 at 20.30.14 (1).jpeg', 'g_tfmini_etiqueta', 'TFmini-S: 5~V, interfaz UART.'),
  (D/'fotos/TFmini-S lidar/WhatsApp Image 2026-11-25 at 20.30.15.jpeg', 'g_tfmini_mano', 'TFmini-S, el lidar lateral izquierdo, con su caja.'),
  (D/'fotos/TFmini-S lidar/WhatsApp Image 2026-11-25 at 20.30.14.jpeg', 'g_tfmini_cables', 'TFmini-S con sus cables (verde TX, rojo 5~V, negro GND).'),
  (H/'Imágenes/Lidar/lidar.jpeg', 'g_lidar', 'TFmini-S con el conector.'),
  (H/'Imágenes/Lidar/caja.jpeg', 'g_lidar_caja', 'Caja del TFmini-S.'),
  (D/'fotos/TFmini-S lidar/WhatsApp Image 2026-11-25 at 20.30.15 (1).jpeg', 'g_tfmini_frente', 'TFmini-S de frente.'),
  (D/'fotos/IMU/IMU.jpeg', 'g_imu', 'Módulo de la IMU (MPU-6500, I²C).'),
  (D/'fotos/GPS/GPS_UP501.jpg', 'g_gps', 'GPS Fastrax UP501 (pin 1 a la derecha).'),
  (D/'fotos/HAT_pi_5/pi5_placa.jpg', 'g_pi5_placa', 'Raspberry Pi 5.'),
  (D/'fotos/HAT_pi_5/pi5_pines.jpg', 'g_pi5_pines', 'Los 40 pines de la Pi 5.'),
  (D/'fotos/CABLE_pi5/IMG_20261106_163633.jpg', 'g_cable_pi1', 'Cable de la Pi 5 (carpeta \\texttt{CABLE\\_pi5}).'),
  (D/'fotos/CABLE_pi5/IMG_20261106_163643.jpg', 'g_cable_pi2', 'Cable de la Pi 5 (2).'),
  (D/'fotos/esp32 wroom 32D/esp32 wroom 32d.jpeg', 'g_wroom', 'ESP32-WROOM-32D (brazo).'),
  (D/'fotos/esp32 wroom 32D/diagram-3200 (1).png', 'g_wroom_pinout', 'Pines de la WROOM.'),
  (D/'fotos/bumpers/circuito.jpeg', 'g_bumper', 'Microinterruptor de un bumper.'),
  (D/'fotos/bumpers/WhatsApp Image 2026-10-19 at 17.18.49.jpeg', 'g_bumper_palanca', 'Microinterruptor con palanca.'),
  (D/'fotos/encoder_articulacion/encoder_articualcion.png', 'g_encoder_art', 'Hoja del encoder de las articulaciones.'),
  (R1/'Entrega 6/Imagenes/fig8.jpg', 'g_encoder_hall', 'Encoder Hall de los motores 36GP-555.'),
  (R1/'Entrega 6/Imagenes/fig3.png', 'g_ibt2', 'Driver IBT-2 (BTS7960), uno por motor.'),
  (R2/'Entrega 3/Imágenes/Driver_Motor_Brazo.jpg', 'g_ibt2_brazo', 'Los tres IBT-2 del brazo.'),
  (D/'fotos/pinza/Captura desde 2026-09-28 16-37-00.png', 'g_servo', 'Servo RDS3218 de la pinza (20~kg·cm).'),
 ],
 'firmware': [
  (R1/'Entrega 6/Imagenes/Fig10.png', 'g_lazo', 'Control en cascada de cada articulación: posición (P) sobre velocidad (PI).'),
  (R1/'Entrega 6/Imagenes/Fig7a.png', 'g_lazo_abierto', 'Barrido en lazo abierto: velocidad según el duty.'),
  (R1/'Entrega 6/Imagenes/Fig13.png', 'g_j1_resp', 'J1 en el robot: posición pedida, real y simulada (P sobre PI).'),
  (R1/'Entrega 6/Imagenes/Fig14.png', 'g_j2_resp', 'J3 en el robot: posición pedida, real y simulada.'),
 ],
 'vision': [
  (R1/'Entrega 8/Evidencias/Fig10_mastil_en_base.jpg', 'g_mastil', 'El mástil de las cámaras en la base.'),
  (R1/'Entrega 8/Evidencias/Fig11_soporte_frontal.jpg', 'g_soporte_frente', 'Soporte de las cámaras, de frente.'),
  (R1/'Entrega 8/Evidencias/Fig13_soporte_costado.jpg', 'g_soporte_costado', 'Soporte de las cámaras, de costado.'),
  (R1/'Entrega 8/Evidencias/Fig14_soporte_lateral_pi.jpg', 'g_soporte_pi', 'La Pi junto a las cámaras.'),
  (R1/'Entrega 8/Evidencias/Fig15_calibracion_par.png', 'g_calibracion', 'Un par de la calibración estéreo.'),
  (R1/'Entrega 8/imagenes /soporte/Fig6_soporte_cad.png', 'g_soporte_cad', 'CAD del soporte de las cámaras.'),
  (R1/'Entrega 8/Evidencias/Fig19_predicciones_validacion.jpg', 'g_predicciones', 'Predicciones del detector sobre la validación.'),
  (R1/'Entrega 8/Evidencias/Fig18_matriz_confusion.png', 'g_confusion', 'Matriz de confusión del detector.'),
  (R1/'Entrega 8/Evidencias/Fig7_estacion_robot.jpg', 'g_estacion', 'La estación de prueba con el limonero.'),
  (R2/'Entrega 7/imagenes/Fig8.png', 'g_app_vision', 'Detecciones en la pantalla Visión de la app.'),
 ],
 'ik': [
  (R1/'Entrega 9/Imagenes/Fig02_cadena_cinematica.jpg', 'g_cadena', 'Cadena cinemática: J1-J3, muñeca y pinza.'),
  (R1/'Entrega 9/Imagenes/Fig03_cuatro_barras_60mm.jpg', 'g_cuatro_barras_60', 'Cuatro barras con el balancín de 60~mm.'),
  (R1/'Entrega 7/Imagenes/fig_cuatro_barras_60mm.png', 'g_cuatro_barras', 'Cuatro barras del codo con el balancín de 60~mm.'),
  (R1/'Entrega 7/Imagenes/Fig19_cuatro_barras_montado.jpg', 'g_cuatro_barras_foto', 'El cuatro barras montado.'),
 ],
 'demo': [
  (R1/'Entrega 9/Imagenes/Fig11_cobertura_por_paradas.jpg', 'g_cobertura', 'Limones alcanzables según la cantidad de paradas alrededor del árbol.'),
  (R1/'Entrega 9/Imagenes/Fig13_pasos_cosecha.jpg', 'g_pasos_cosecha', 'Los pasos de la cosecha de un limón.'),
  (R1/'Entrega 9/Imagenes/Fig06_arquitectura.jpg', 'g_arquitectura', 'Arquitectura: Pi 5, ESP32 de la base y del brazo, cámaras y GPS.'),
  (R1/'Entrega 9/Imagenes/Fig09_sensores_seguridad_base.jpg', 'g_sensores_base', 'Sensores de seguridad de la base.'),
  (H/'Documentos/arturito.jpeg', 'g_app_sensores', 'La app: sensores de la base y pitidos de cada uno.'),
  (R2/'Entrega 7/imagenes/Fig1.png', 'g_app_arq', 'App, puente y ROS~2 en la Pi.'),
  (R2/'Entrega 7/imagenes/Fig10.png', 'g_app_estado', 'Pantalla Estado: sensores, batería y alertas.'),
  (R2/'Entrega 7/imagenes/Fig4.png', 'g_app_control', 'Pantalla Control: base, brazo y pinza.'),
  (R2/'Entrega 7/imagenes/Fig6.png', 'g_app_recolector', 'Modo Recolector con las detecciones.'),
  (R2/'Entrega 7/imagenes/Fig11.png', 'g_app_conexion', 'Pantalla Conexión.'),
  (R2/'Entrega 7/imagenes/Fig9.png', 'g_app_mapa', 'Pantalla Mapa con la zona de trabajo.'),
  (R2/'Entrega 7/imagenes/Fig7.png', 'g_app_fsm', 'Estados de la misión en el puente.'),
  (R2/'Entrega 7/imagenes/Fig5.png', 'g_app_secuencia', 'Secuencia de un comando de la app hasta el ESP32.'),
  (R2/'Entrega 7/imagenes/Fig2.png', 'g_app_topicos', 'Tópicos entre el puente y las placas.'),
 ],
}
TODAS = [p for r in (R1, R2) for p in r.rglob('*') if p.is_file()]
def buscar(src):
    if src.exists(): return src
    m = [p for p in TODAS if p.name.lower() == src.name.lower()]
    if not m: raise SystemExit(f'no encuentro {src}')
    return sorted(m, key=lambda p: (src.parent.parent.name not in str(p), len(str(p))))[0]
for cap, fotos in G.items():
    tex = ['% Generado por galeria.py (1/12): fotos de docs/fotos, ~/Imágenes y las entregas de R1 y R2.',
           '\\section{Fotos}', '']
    for k in range(0, len(fotos), 2):
        par = fotos[k:k + 2]
        tex.append('\\begin{figure}[H]\\centering')
        for src, dest, txt in par:
            src = buscar(src); im = ImageOps.exif_transpose(Image.open(src))
            png = src.suffix.lower() == '.png' and dest in ('g_lazo', 'g_lazo_abierto', 'g_j1_resp', 'g_j2_resp',
                  'g_cuatro_barras', 'g_app_arq', 'g_app_fsm', 'g_app_secuencia', 'g_app_topicos', 'g_confusion',
                  'g_wroom_pinout', 'g_encoder_art', 'g_app_sensores')
            im.thumbnail((1400, 1400))
            if png:
                name = dest + '.png'; im.save(FIG / name, optimize=True)
            else:
                name = dest + '.jpg'; im.convert('RGB').save(FIG / name, quality=80, optimize=True)
            w = '0.48\\textwidth' if len(par) == 2 else '0.75\\textwidth'
            tex.append(f'\\begin{{subfigure}}[t]{{{w}}}\\centering')
            tex.append(f'\\includegraphics[width=\\linewidth,height=6.5cm,keepaspectratio]{{{name}}}')
            tex.append(f'\\caption{{{txt}}}\\end{{subfigure}}\\hfill')
        tex.append('\\end{figure}\n')
    (CAP / f'fotos_{cap}.tex').write_text('\n'.join(tex))
    print(cap, len(fotos))
