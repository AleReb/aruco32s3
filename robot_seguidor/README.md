# Robot seguidor de ArUco con XIAO ESP32S3 Sense

Firmware autónomo para un chasis diferencial de dos ruedas, una cámara orientada hacia delante y un puente H doble con dos entradas de dirección por motor. Usa el detector AprilTag del proyecto con el diccionario ArUco `DICT_4X4_50`. Empieza a decidir movimientos al recibir capturas válidas.

## Cableado

| XIAO | GPIO | Conexión |
| --- | --- | --- |
| D0 | 1 | IN1, avance del motor izquierdo |
| D1 | 2 | IN2, retroceso del motor izquierdo |
| D2 | 3 | IN3, avance del motor derecho |
| D3 | 4 | IN4, retroceso del motor derecho |
| GND | — | Tierra común con el puente H |
| D4 y D5 | 5 y 6 | Disponibles para el futuro sensor I²C (SDA y SCL) |

Usa un puente que acepte señales lógicas de 3,3 V y conecta la alimentación de potencia de los motores a VM del puente. Si tu módulo tiene ENA/ENB, PWM o STBY, fíjalos en el estado de habilitación que indique su fabricante. Durante el pulso, solo la entrada del sentido activo queda alta. Ambas entradas quedan bajas al detenerse. D2/GPIO3 también es un pin de configuración al arrancar. [Pinout de la XIAO](https://wiki.seeedstudio.com/xiao_esp32s3_pin_multiplexing/) · [GPIO del ESP32-S3](https://docs.espressif.com/projects/esp-idf/en/release-v5.3/esp32s3/api-reference/peripherals/gpio.html)

El LED naranja integrado en GPIO21 se enciende con nivel bajo. Este pin comparte la selección de la microSD. En esta variante se dedica al LED y el reloj de la ranura se mantiene bajo. [LED de la XIAO](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/) · [Cableado de la microSD](https://wiki.seeedstudio.com/xiao_esp32s3_sense_filesystem/)

## Comportamiento

- **Marcador visible, LED fijo.** Avanza recto dentro de ±20 px del centro. Corrige desvíos moderados con un pulso en la rueda exterior y gira sobre su eje si el desvío alcanza 65 px.
- **Marcador cerca, LED fijo.** Acorta los pulsos a medida que crece el marcador y para al alcanzar 96 px de lado aparente. Con el marcador de 20 mm de frente y la focal provisional de 240 px, equivale aproximadamente a 5 cm desde la cámara. El enfoque, la inclinación y la geometría del chasis afectan la distancia real. Tras parar, el robot vuelve a avanzar cuando el lado aparente del mismo marcador baja de 86 px.
- **Primera pérdida.** Se detiene y vuelve a mirar. Desde el segundo fotograma consecutivo vacío, el LED parpadea y busca sobre su eje. Parte hacia la izquierda y alterna el giro para explorar ambos lados. Si perdió el marcador durante el tramo final del acercamiento, espera detenido hasta volver a detectar uno.
- **Varios marcadores.** Conserva el ID anterior mientras esté visible. En su ausencia elige el de mayor área aparente. Una coincidencia exacta se acepta directamente y una lectura corregida requiere un margen mínimo de 20.
- **Error de cámara o detector.** Las salidas de los motores quedan a cero y el LED se apaga.

Captura en gris a **320×240**, busca contornos a 160×120 y refina los bordes y decodifica a resolución completa. Los motores reciben pulsos digitales. El ajuste inicial usa hasta 60 ms de avance, hasta 35 ms de giro y 250 ms de pausa. Tras cada pulso, el robot espera la pausa y analiza un fotograma capturado después para evitar corregir con una imagen tomada mientras se movía. El avance se acorta hasta la mitad del máximo cerca del marcador.

## Calibrar desde el visor

Con el robot conectado por USB, cierra el monitor serie y abre `python3 visor_aruco.py` desde la raíz. La pestaña **Robot** muestra los valores de la placa y si el ArUco está visible.

1. Pulsa **Pausar**. Ajusta el pulso máximo de avance y de giro en milisegundos. Reduce el pulso para dar un paso más pequeño y aumenta la pausa si necesitas más tiempo para volver a ver el marcador.
2. Pulsa **Guardar en la placa**. Los valores se conservan al reiniciar y se usan aunque el USB esté desconectado.
3. Usa **Avance**, **Izquierda** o **Derecha** para activar un solo pulso con los valores guardados. Con ruedas de 65 mm, prueba el pulso mínimo que las mueva de forma repetible bajo el peso del robot. Luego pulsa **Reanudar** para probar el seguimiento con el marcador.

## Compilar y probar

Desde la raíz del repositorio, con la dependencia AprilTag instalada como se indica en el [README principal](../README.md), entra al proyecto independiente y compílalo.

```sh
. ~/esp/esp-idf/export.sh
cd robot_seguidor
idf.py build
```

Para probar el sentido de giro, empieza con las ruedas levantadas. Cierra el visor que tenga abierto el puerto. La carga de este binario cambia la aplicación que arranca en la placa.

```sh
(cd build && python -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 115200 --no-stub --after hard_reset write_flash @flash_args)
idf.py -p /dev/ttyACM0 monitor
```

Presenta el [ID 17](../marcadores/aruco-4x4-50-id-17.svg) a la izquierda, al centro y a la derecha, y luego retíralo. Si una rueda gira al revés cuando el registro indica `avance`, intercambia los dos cables de **ese motor** en la salida del puente, con la alimentación de potencia desconectada. Para volver al firmware de fotos y coordenadas, usa el procedimiento de carga del README principal desde la raíz.
