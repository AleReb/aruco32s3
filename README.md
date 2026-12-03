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

En una copia nueva del proyecto, selecciona el chip una vez con `idf.py set-target esp32s3`. Para compilar, subir el firmware por USB serial y abrir el monitor, ejecuta estos comandos desde la raíz del proyecto.

```sh
. ~/esp/esp-idf/export.sh
idf.py build
(cd build && python -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 115200 --no-stub --after hard_reset write_flash @flash_args)
idf.py -p /dev/ttyACM0 monitor
```

La carga usa el cargador ROM del ESP32-S3 y las direcciones generadas al compilar. En el monitor, escribe `estado` y pulsa Enter para verificar el arranque. Sal con **Ctrl+]**.

La revisión indicada incluye `aruco/tagAruco4x4_50.c`. ESP-IDF descarga
`esp32-camera` mediante el gestor de componentes. Sustituye `/dev/ttyACM0` por el puerto de tu placa.
Si el puerto de flasheo no aparece, mantén BOOT pulsado al conectar la XIAO.

Abre uno de los marcadores de prueba incluidos, de la familia `DICT_4X4_50`:
[ID 0](marcadores/aruco-4x4-50-id-0.svg),
[ID 1](marcadores/aruco-4x4-50-id-1.svg) o
[ID 17](marcadores/aruco-4x4-50-id-17.svg).
Puedes mostrarlo en pantalla para comprobar el ID o imprimirlo al 100 %.
El lado exterior del cuadrado negro de los SVG mide 20 mm al imprimir a tamaño real. Comprueba la medida con una regla y conserva el margen blanco alrededor. Para otro diccionario que exista en el directorio
`aruco/` de AprilTag 3, configura la familia al compilar:

```sh
idf.py -D ARUCO_FAMILY=tagAruco5x5_100 build
```

## Control por USB serial

El firmware arranca en **320×240**, en escala de grises. Cada dos segundos envía por serial los FPS recientes y las estadísticas del intervalo, incluso cuando no ve ningún ID. En `idf.py monitor`, escribe un comando y pulsa **Enter**. La placa responde por el mismo puerto.

| Comando | Efecto |
| --- | --- |
| `res 160x120` | Captura a 160×120 y busca contornos a 106×80 para reducir el trabajo por imagen. |
| `res 320x240` | Captura a 320×240 y busca contornos a 160×120. Prueba este modo si cuesta leer un marcador lejano. |
| `foto` | Envía una captura de la cámara al visor a la resolución activa. |
| `foto sd` | Guarda además el mismo fotograma en la microSD de la XIAO Sense. |
| `estado` | Muestra resolución, FPS del bucle completo, tiempo medio del detector en ms, fotogramas con algún ID, total procesado y cuadrados candidatos desde el último cambio de modo. |
| `detalle on` | Refina la pose y añade XYZ, el error de reproyección y, si hay dos soluciones, su ambigüedad. |
| `detalle off` | Vuelve a la salida compacta. |

La resolución se cambia entre capturas y se restablece al reiniciar. Para comparar los modos, mantén el marcador a la misma distancia y con la misma luz. Consulta `estado` tras unos segundos en cada modo y compara tanto `fps` como la proporción `con_id / procesados`.

Cada lectura envía una línea JSON con el fotograma, ID, margen, bits corregidos, tamaño de la imagen (`size_px`), centro en píxeles (`center_px`), cuatro esquinas ordenadas (`corners_px`) y profundidad del centro (`z_mm`). Una profundidad inválida se envía como `null`. El detector lee las celdas en la imagen original y permite corregir una celda en diccionarios con distancia de Hamming de al menos 3. `hamming` vale 0 para una coincidencia exacta y 1 para una lectura corregida. `margin` indica el contraste de los bits. Las coincidencias exactas se publican directamente. Una corrección de un bit requiere un margen mínimo de 20. En el OV3660, el firmware aplica la orientación vertical del [ejemplo de cámara de Espressif](https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/Camera/CameraWebServer/CameraWebServer.ino).

En el resumen, `candidatos` cuenta los cuadriláteros encontrados y `con_id` cuenta los fotogramas con algún código reconocido. Para probar el recorrido completo, muestra a la cámara el marcador ID 17 enlazado arriba con su borde blanco visible.

## Visor en Python y profundidad

Cierra el monitor serie del IDE. Desde la raíz del proyecto, abre el visor con Python 3, Tkinter y pySerial. En Debian o Raspberry Pi OS puedes instalar las dependencias con `sudo apt install python3-tk python3-serial`.

```sh
python3 visor_aruco.py
```

Selecciona el **Puerto** y pulsa **Conectar**. La lista se actualiza al desplegarla. Para cambiar de placa, pulsa **Desconectar**. El visor intenta conectar al detectar la XIAO de Espressif. También puedes indicar el puerto al arrancar con `--puerto /dev/ttyACM0`.

- **Resolución** cambia la captura entre 160×120 y 320×240.
- **Serial** muestra las detecciones, los FPS y las respuestas de la placa. Los datos de imagen se muestran en la pestaña **Foto**.
- **Tomar foto** muestra una captura en escala de grises de la cámara. Antes de transmitirla, el ESP32 dibuja el contorno y el centro de cada ArUco aceptado en ese mismo fotograma. La etiqueta muestra el ID, X e Y del centro en píxeles desde la esquina superior izquierda, y Z en milímetros. El PNG del visor y el PGM de la microSD incluyen las mismas marcas. El visor comprueba la integridad de la captura.
- **Copiar a microSD** guarda la misma captura en formato PGM en la raíz de la tarjeta FAT de la XIAO, con nombres como `F0000001.PGM`. Activa la casilla antes de tomar la foto. El resultado aparece junto a la imagen. El firmware monta la tarjeta para la captura y la desmonta al finalizar. [Ranura microSD de la XIAO Sense](https://wiki.seeedstudio.com/es/xiao_esp32s3_sense_filesystem/)

El visor dibuja cada marcador donde lo ve la cámara, usando sus cuatro esquinas. La arista amarilla indica su orientación. La etiqueta muestra el ID y Z en centímetros. Si se pierde una lectura, el dibujo caduca tras 1,5 segundos. Cierra la ventana para liberar el puerto.

El firmware calcula Z a partir de la homografía, las focales del modo activo y los **20 mm de lado exterior del borde negro**. Z mide la profundidad del centro sobre el eje óptico de la cámara. Los márgenes blancos quedan fuera del tamaño físico. Si muestras un marcador en pantalla, ajusta el zoom y mide el cuadrado negro con una regla. Para otros tamaños, cambia `marker_side_mm` en `main/main.c`.

Las focales iniciales de 120 y 240 px son provisionales. El visor marca esa profundidad con ≈. Con `detalle on` se refina la pose y se transmite también `xyz_mm` (X hacia la derecha, Y hacia abajo, Z hacia adelante) y `rms_px`. Para comprobar la exactitud en milímetros, compara con distancias físicas conocidas.

## Calibrar después

Captura imágenes de un tablero ChArUco con la misma XIAO y con la misma
resolución, orientación y modo de sensor usados para medir. Cubre centro y
bordes desde varios ángulos. Obtén `fx, fy, cx, cy` y los cinco coeficientes
`k1, k2, p1, p2, k3` del modelo estándar de OpenCV. Copia los valores en `intrinsics` del modo correspondiente en `modes`,
activa su campo `calibrated` y recompila. La calibración se puede
obtener en una computadora una sola vez. La XIAO aplica esos parámetros
durante todas las mediciones. Puedes usar **Tomar foto** y **Guardar PNG** para reunir las imágenes del tablero.

## Enfoque y verificación

- La captura utiliza un framebuffer en PSRAM. Cada imagen ocupa 18,75 KiB en 160×120 y 75 KiB en 320×240. El detector refina los bordes y lee las celdas en la imagen de captura.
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
