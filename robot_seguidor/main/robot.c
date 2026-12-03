#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pthread.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "seguimiento.h"
#include ARUCO_HEADER

static const char *TAG = "robot";
enum {
    LED_USUARIO = GPIO_NUM_21, SD_CLK = GPIO_NUM_7,
    PRIORIDAD_DETECTOR = 5,
    CONTROL_US = 2000,
    MAX_EDAD_FOTOGRAMA_US = 1000000,
};

// Cada fila corresponde a una rueda, con avance y retroceso en ese orden.
static const gpio_num_t pines_motores[][2] = {
    {GPIO_NUM_1, GPIO_NUM_2}, {GPIO_NUM_3, GPIO_NUM_4},
};

typedef struct {
    int sentido[2];
    int64_t fin_us;
} orden_motores_t;

static portMUX_TYPE bloqueo_motores = portMUX_INITIALIZER_UNLOCKED;
static orden_motores_t orden_motores;
static int64_t fotograma_desde_us;
static ajuste_robot_t ajuste = {.avance_ms = 60, .giro_ms = 35, .pausa_ms = 250};
static nvs_handle_t memoria;
static bool memoria_disponible;
static bool pausado;
static bool telemetria;

static const camera_config_t camara = {
    .pin_pwdn = -1, .pin_reset = -1,
    .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
    .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14,
    .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
    .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13,
    .xclk_freq_hz = 20000000, .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_GRAYSCALE, .frame_size = FRAMESIZE_QVGA,
    .fb_count = 2, .fb_location = CAMERA_FB_IN_PSRAM, .grab_mode = CAMERA_GRAB_LATEST,
};

static bool ordenar_motores(mando_t mando, int64_t vence_us)
{
    orden_motores_t orden = {0};
    if (mando.duracion_ms) {
        const int64_t ahora = esp_timer_get_time();
        if (ahora < fotograma_desde_us || ahora >= vence_us) return false;
        int64_t fin_us = ahora + (int64_t)mando.duracion_ms * 1000;
        if (fin_us > vence_us) fin_us = vence_us;
        orden = (orden_motores_t){.sentido = {mando.izquierdo, mando.derecho}, .fin_us = fin_us};
        fotograma_desde_us = fin_us + (int64_t)ajuste.pausa_ms * 1000;
    }

    portENTER_CRITICAL(&bloqueo_motores);
    orden_motores = orden;
    portEXIT_CRITICAL(&bloqueo_motores);
    return true;
}

static void actualizar_motores(void *arg)
{
    (void)arg;
    static int aplicado[2];
    portENTER_CRITICAL(&bloqueo_motores);
    const orden_motores_t orden = orden_motores;
    portEXIT_CRITICAL(&bloqueo_motores);

    const bool activo = esp_timer_get_time() < orden.fin_us;
    for (int rueda = 0; rueda < 2; ++rueda) {
        const int actual = aplicado[rueda];
        const int siguiente = activo ? orden.sentido[rueda] : 0;
        if (siguiente == actual) continue;
        if (actual) gpio_set_level(pines_motores[rueda][actual < 0], 0);
        if (siguiente) gpio_set_level(pines_motores[rueda][siguiente < 0], 1);
        aplicado[rueda] = siguiente;
    }
}

static void iniciar_salidas(void)
{
    // Precargar niveles antes de habilitar las salidas. GPIO21 también es CS de la SD.
    uint64_t pines = (1ULL << SD_CLK) | (1ULL << LED_USUARIO);
    for (int rueda = 0; rueda < 2; ++rueda) {
        for (int sentido = 0; sentido < 2; ++sentido) {
            const gpio_num_t pin = pines_motores[rueda][sentido];
            gpio_set_level(pin, 0);
            pines |= 1ULL << pin;
        }
    }
    gpio_set_level(SD_CLK, 0);
    gpio_set_level(LED_USUARIO, 1);
    const gpio_config_t salidas = {.pin_bit_mask = pines, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&salidas));
}

static void iniciar_control_motores(void)
{
    esp_timer_handle_t control;
    const esp_timer_create_args_t args = {
        .callback = actualizar_motores, .name = "motores", .skip_unhandled_events = true,
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &control));
    ESP_ERROR_CHECK(esp_timer_start_periodic(control, CONTROL_US));
}

static bool ajuste_valido(long avance, long giro, long pausa)
{
    return avance >= 20 && avance <= 240 && giro >= 20 && giro <= 150 && pausa >= 80 && pausa <= 2000;
}

static void cargar_ajuste(void)
{
    memoria_disponible = nvs_flash_init() == ESP_OK && nvs_open("robot", NVS_READWRITE, &memoria) == ESP_OK;
    if (!memoria_disponible) {
        ESP_LOGW(TAG, "Memoria de calibración no disponible");
        return;
    }
    ajuste_robot_t guardado;
    size_t tamano = sizeof(guardado);
    if (nvs_get_blob(memoria, "calibracion", &guardado, &tamano) == ESP_OK && tamano == sizeof(guardado) &&
        ajuste_valido(guardado.avance_ms, guardado.giro_ms, guardado.pausa_ms)) {
        ajuste = guardado;
    }
}

static void informar_ajuste(void)
{
    printf("robot config %u %u %u %d\n", (unsigned)ajuste.avance_ms, (unsigned)ajuste.giro_ms,
           (unsigned)ajuste.pausa_ms, pausado);
}

static void guardar_ajuste(const char *valores)
{
    long numeros[3];
    const char *inicio = valores;
    for (int i = 0; i < 3; ++i) {
        char *fin;
        numeros[i] = strtol(inicio, &fin, 10);
        if (fin == inicio || *fin != (i == 2 ? '\0' : ' ')) {
            puts("robot error Introduce avance, giro y pausa en milisegundos.");
            return;
        }
        if (i < 2) inicio = fin + 1;
    }
    if (!ajuste_valido(numeros[0], numeros[1], numeros[2])) {
        puts("robot error Avance 20–240 ms, giro 20–150 ms, pausa 80–2000 ms.");
        return;
    }
    const ajuste_robot_t nuevo = {.avance_ms = numeros[0], .giro_ms = numeros[1], .pausa_ms = numeros[2]};
    ordenar_motores((mando_t){0}, 0);
    if (!memoria_disponible || nvs_set_blob(memoria, "calibracion", &nuevo, sizeof(nuevo)) != ESP_OK ||
        nvs_commit(memoria) != ESP_OK) {
        puts("robot error No se pudo guardar la calibración en la placa.");
        return;
    }
    ajuste = nuevo;
    informar_ajuste();
}

static void probar_pulso(const char *movimiento)
{
    if (!pausado) {
        puts("robot error Pausa el seguimiento antes de probar un pulso.");
        return;
    }
    mando_t mando = {.izquierdo = 1, .derecho = 1, .duracion_ms = ajuste.giro_ms};
    if (strcmp(movimiento, "izq") == 0) {
        mando.izquierdo = -1;
    } else if (strcmp(movimiento, "der") == 0) {
        mando.derecho = -1;
    } else if (strcmp(movimiento, "avance") == 0) {
        mando.duracion_ms = ajuste.avance_ms;
    } else {
        puts("robot error Movimiento de prueba desconocido.");
        return;
    }
    if (ordenar_motores(mando, esp_timer_get_time() + MAX_EDAD_FOTOGRAMA_US)) {
        printf("robot prueba %u ms\n", mando.duracion_ms);
    } else {
        puts("robot error Espera a que el robot se asiente.");
    }
}

static void ejecutar_comando(const char *linea, seguimiento_t *estado)
{
    if (strcmp(linea, "estado") == 0) {
        telemetria = true;
        informar_ajuste();
    } else if (strncmp(linea, "robot ajustar ", 14) == 0) {
        guardar_ajuste(linea + 14);
    } else if (strcmp(linea, "robot pausa") == 0) {
        pausado = true;
        ordenar_motores((mando_t){0}, 0);
        informar_ajuste();
    } else if (strcmp(linea, "robot seguir") == 0) {
        pausado = false;
        estado->ausentes = 0;
        estado->paso_busqueda = 0;
        informar_ajuste();
    } else if (strncmp(linea, "robot probar ", 13) == 0) {
        probar_pulso(linea + 13);
    } else {
        puts("robot error Comando desconocido.");
    }
}

static void leer_comandos(seguimiento_t *estado)
{
    static char linea[48];
    static size_t usados;
    static bool invalida;
    char entrada[64];
    const int total = usb_serial_jtag_read_bytes(entrada, sizeof(entrada), 0);
    for (int i = 0; i < total; ++i) {
        const char c = entrada[i];
        if (c == '\n' || c == '\r') {
            if (invalida) {
                puts("robot error Comando inválido.");
            } else if (usados) {
                linea[usados] = '\0';
                ejecutar_comando(linea, estado);
            }
            usados = 0;
            invalida = false;
        } else if (c >= ' ' && c <= '~' && usados < sizeof(linea) - 1) {
            linea[usados++] = c;
        } else {
            invalida = true;
        }
    }
}

void app_main(void)
{
    iniciar_salidas();
    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    usb_serial_jtag_vfs_use_driver();
    cargar_ajuste();
    if (!heap_caps_get_total_size(MALLOC_CAP_SPIRAM) || esp_camera_init(&camara) != ESP_OK) {
        ESP_LOGE(TAG, "Error al iniciar cámara o PSRAM");
        return;
    }
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor && sensor->id.PID == OV3660_PID && sensor->set_vflip(sensor, 1) != 0) {
        ESP_LOGE(TAG, "Error al orientar la imagen");
        return;
    }
    vTaskPrioritySet(NULL, PRIORIDAD_DETECTOR);
    esp_pthread_cfg_t worker = esp_pthread_get_default_config();
    worker.stack_size = 48 * 1024;
    worker.prio = PRIORIDAD_DETECTOR;
    worker.thread_name = "aruco";
    ESP_ERROR_CHECK(esp_pthread_set_cfg(&worker));
    apriltag_detector_t *detector = apriltag_detector_create();
    apriltag_family_t *familia = ARUCO_CREATE();
    detector->quad_decimate = 2.0f;
    detector->refine_edges = true;
    detector->nthreads = CONFIG_FREERTOS_NUMBER_OF_CORES;
    apriltag_detector_add_family_bits(detector, familia, familia->h >= 3 ? 1 : 0);
    if (!familia->impl) {
        ESP_LOGE(TAG, "Error al cargar el diccionario");
        return;
    }
    iniciar_control_motores();
    seguimiento_t estado = {.objetivo_id = -1};
    bool led_encendido = false;

    int64_t inicio = esp_timer_get_time();
    unsigned cuadros = 0, con_id = 0;
    const char *const nombres[] = {"parado", "avance", "alinear izq", "alinear der", "buscar izq", "buscar der"};
    for (;;) {
        leer_comandos(&estado);
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb || fb->format != PIXFORMAT_GRAYSCALE || fb->width != 320 ||
            fb->height != 240 || fb->len != 320 * 240) {
            if (fb) esp_camera_fb_return(fb);
            ordenar_motores((mando_t){0}, 0);
            gpio_set_level(LED_USUARIO, 1);
            ESP_LOGW(TAG, "Error de captura");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        const int64_t captura_us = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;
        if (captura_us < fotograma_desde_us) {
            esp_camera_fb_return(fb);
            vTaskDelay(1);
            continue;
        }
        image_u8_t imagen = {.width = fb->width, .height = fb->height,
                             .stride = fb->width, .buf = fb->buf};
        zarray_t *ids = apriltag_detector_detect(detector, &imagen);
        if (!detector->wp && detector->nthreads > 1) {
            if (ids) apriltag_detections_destroy(ids);
            detector->nthreads = 1;
            ids = apriltag_detector_detect(detector, &imagen);
        }
        esp_camera_fb_return(fb);
        if (!ids || !detector->wp) {
            if (ids) apriltag_detections_destroy(ids);
            ordenar_motores((mando_t){0}, 0);
            gpio_set_level(LED_USUARIO, 1);
            ESP_LOGE(TAG, "Error del detector");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        const int64_t ahora = esp_timer_get_time();
        const int64_t vence_us = captura_us + MAX_EDAD_FOTOGRAMA_US;
        if (ahora >= vence_us) {
            ordenar_motores((mando_t){0}, 0);
            apriltag_detections_destroy(ids);
            gpio_set_level(LED_USUARIO, 1);
            ESP_LOGW(TAG, "Fotograma vencido (%lld ms)", (long long)((ahora - captura_us) / 1000));
            continue;
        }
        const mando_t mando = decidir_movimiento(&estado, ids, &ajuste);
        apriltag_detections_destroy(ids);
        if (!pausado) ordenar_motores(mando, vence_us);
        bool visible = estado.ausentes == 0;
        const bool buscando = !pausado && (mando.movimiento == BUSCAR_IZQUIERDA || mando.movimiento == BUSCAR_DERECHA);
        led_encendido = visible || (buscando && !led_encendido);
        gpio_set_level(LED_USUARIO, !led_encendido);
        if (telemetria && usb_serial_jtag_is_connected()) {
            printf("robot vista %d %.0f %s\n", visible ? estado.objetivo_id : -1,
                   mando.lado_px, pausado ? "pausado" : nombres[mando.movimiento]);
        }
        ++cuadros;
        con_id += visible;
        if (ahora - inicio >= 2000000) {
            ESP_LOGI(TAG, "%.1f FPS | con ID %u/%u | ID %d | %s | lado %.0f px | pulso %u ms",
                     cuadros * 1e6 / (ahora - inicio), con_id, cuadros, visible ? estado.objetivo_id : -1,
                     nombres[mando.movimiento], mando.lado_px, mando.duracion_ms);
            inicio = ahora;
            cuadros = con_id = 0;
        }
    }
}
