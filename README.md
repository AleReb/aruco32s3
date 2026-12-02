# ArUco XYZ en XIAO ESP32S3 Sense

La XIAO captura imágenes, identifica ArUcos y calcula la posición de cada
marcador localmente. El USB serial sirve para leer los resultados. El firmware
funciona sin Wi-Fi y sin un procesador externo durante las mediciones.

## Compilar y probar detección

Con ESP-IDF 5.4 o 5.5 instalado y su entorno activado, descarga la dependencia
si todavía no existe la carpeta `components/apriltag/upstream`:

```sh
git init components/apriltag/upstream
git -C components/apriltag/upstream fetch --depth 1 https://github.com/AprilRobotics/apriltag.git b7c0ebe9aa20f82ec7a828579004f9e706bfecd9
git -C components/apriltag/upstream checkout --detach FETCH_HEAD
```

Desde la raíz del proyecto:

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

La revisión indicada incluye `aruco/tagAruco4x4_50.c`. ESP-IDF descarga
`esp32-camera` mediante el gestor de componentes. Sustituye `/dev/ttyACM0` por el puerto de tu placa.
Si el puerto de flasheo no aparece, mantén BOOT pulsado al conectar la XIAO.

Abre uno de los marcadores de prueba incluidos, de la familia `DICT_4X4_50`:
[ID 0](marcadores/aruco-4x4-50-id-0.svg),
[ID 1](marcadores/aruco-4x4-50-id-1.svg) o
[ID 17](marcadores/aruco-4x4-50-id-17.svg).
Puedes mostrarlo en pantalla para comprobar el ID o imprimirlo al 100 %.
El cuadrado negro mide 60 mm en el SVG. Para activar XYZ, mide el lado
real de la copia impresa y conserva el margen blanco alrededor. Para otro diccionario que exista en el directorio
`aruco/` de AprilTag 3, configura la familia al compilar:

```sh
idf.py -D ARUCO_FAMILY=tagAruco5x5_100 build
```

Cada detección emite una línea JSON con `frame`, `id`, `margin` y las cuatro
`corners_px` en píxeles. Sus índices mantienen el orden propio de AprilTag.
El monitor también muestra el PID del sensor y un resumen de FPS, detecciones, tiempo medio del detector y memoria cada cinco segundos.

## Activar XYZ antes de calibrar

En `main/main.c`, cambia `marker_side_mm` al lado exterior del cuadrado negro
medido en milímetros. Usa marcadores del mismo tamaño cuando detectes varios.
Con el valor inicial de cero solo se reportan ID y esquinas.

La focal inicial de 120 px es un valor provisional. Con el tamaño activado,
el firmware agrega `xyz_mm`, `pose: "estimada"` y `rms_px`. X crece hacia
la derecha de la imagen, Y hacia abajo y Z hacia adelante desde la cámara.
Un RMS bajo indica que la pose encaja con las esquinas detectadas. Para medir
exactitud en milímetros, compara contra distancias físicas conocidas.

## Calibrar después

Captura imágenes de un tablero ChArUco con la misma XIAO y con la misma
resolución, orientación y modo de sensor usados para medir. Cubre centro y
bordes desde varios ángulos. Obtén `fx, fy, cx, cy` y los cinco coeficientes
`k1, k2, p1, p2, k3` del modelo estándar de OpenCV. Copia los valores en
`intrinsics`, pon `calibrated = true` y recompila. La calibración se puede
obtener en una computadora una sola vez. La XIAO aplica esos parámetros
durante todas las mediciones. Esta versión no incluye exportación de imágenes
ni una herramienta de calibración.

## Enfoque y verificación

- Escala de grises QQVGA (160 × 120) y un framebuffer en PSRAM. Cada captura
  útil ocupa 18,75 KiB. El detector usa más memoria para sus temporales.
- Detección priorizada en ambos núcleos a 240 MHz. Los contornos se buscan a
  aproximadamente 106 × 80 para reducir el uso de PSRAM. El ajuste de bordes y la lectura de
  las celdas usan el fotograma original de 160 × 120. En diccionarios con distancia de Hamming mínima de
  al menos 3, se puede corregir una celda mal leída.
- La corrección de lente opera sobre las esquinas. Cuando hay distorsión,
  se recalcula la homografía antes de estimar la pose.
- Se comparan las poses candidatas por RMS de reproyección, descartando
  soluciones con esquinas detrás de la cámara. La diferencia de 0,25 px
  en `ambiguous` es un umbral inicial para ajustar con tus pruebas.
- Mide Z a varias distancias conocidas y repite con el marcador centrado,
  hacia los bordes e inclinado. Registra error y dispersión antes de
  comparar resoluciones. Si cambias de resolución, vuelve a calibrar ese modo.

Referencias de [pines de cámara de Seeed](https://wiki.seeedstudio.com/xiao_esp32s3_camera_usage/),
[esp32-camera](https://github.com/espressif/esp32-camera),
[AprilTag 3](https://github.com/AprilRobotics/apriltag) y
[calibración ChArUco](https://docs.opencv.org/4.x/da/d13/tutorial_aruco_calibration.html).
