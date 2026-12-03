#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_camera.h"
#include "photo.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pthread.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pose.h"
#include ARUCO_HEADER

static const char *TAG = "aruco";
enum { DETECTION_PRIORITY = 5 };
static const int64_t report_interval_us = 2000000;
static const float min_corrected_margin = 20.0f;
static const double marker_side_mm = 20.0;  // Outside edge of the black square.

typedef struct {
    const char *name;
    framesize_t size;
    float decimate;
    pose_intrinsics_t intrinsics;
    bool calibrated;
} camera_mode_t;

static const camera_mode_t modes[] = {
    {"320x240", FRAMESIZE_QVGA,  2.0f, {.fx = 240, .fy = 240, .cx = 159.5, .cy = 119.5}, false},
    {"160x120", FRAMESIZE_QQVGA, 1.5f, {.fx = 120, .fy = 120, .cx = 79.5, .cy = 59.5}, false},
};
static const camera_mode_t *active_mode;
static bool detailed;
static bool photo_requested, copy_to_sd;
typedef struct {
    int64_t detect_us;
    unsigned frames;
    unsigned with_id;
    unsigned quads;
} frame_stats_t;

static frame_stats_t totals, last_report;
static int64_t stats_start_us, last_report_us;

static const camera_config_t camera_config = {
    .pin_pwdn = -1, .pin_reset = -1,
    .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
    .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14,
    .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
    .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13,
    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_GRAYSCALE,
    .fb_count = 1, .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};

static void report_detection(const apriltag_detection_t *detection, unsigned frame, image_u8_t *photo)
{
    marker_pose_t pose;
    bool valid = marker_pose(detection, &active_mode->intrinsics, marker_side_mm, detailed, &pose);
    if (photo) {
        mark_photo(photo, detection, valid ? pose.xyz[2] : NAN);
    }
    printf("{\"frame\":%u,\"id\":%d,\"margin\":%.2f,\"hamming\":%d,"
           "\"size_px\":[%u,%u],\"center_px\":[%.3f,%.3f],\"corners_px\":[",
           frame, detection->id, detection->decision_margin, detection->hamming,
           (unsigned)resolution[active_mode->size].width, (unsigned)resolution[active_mode->size].height,
           detection->c[0], detection->c[1]);
    for (int i = 0; i < 4; ++i) {
        printf("%s[%.3f,%.3f]", i ? "," : "",
               detection->p[i][0], detection->p[i][1]);
    }
    if (!valid) {
        puts("],\"z_mm\":null,\"pose\":\"invalida\"}");
        return;
    }
    printf("],\"z_mm\":%.2f,\"pose\":\"%s\"", pose.xyz[2],
           active_mode->calibrated ? "calibrada" : "estimada");
    if (detailed) {
        printf(",\"xyz_mm\":[%.2f,%.2f,%.2f],\"rms_px\":%.3f",
               pose.xyz[0], pose.xyz[1], pose.xyz[2], pose.rms_px);
        if (isfinite(pose.second_rms_px)) {
            printf(",\"second_rms_px\":%.3f,\"ambiguous\":%s",
                   pose.second_rms_px,
                   pose.second_rms_px - pose.rms_px < 0.25 ? "true" : "false");
        }
    }
    puts("}");
}

// Recreate the DMA buffers along with the sensor mode. Called between frames.
static bool start_camera(const camera_mode_t *mode)
{
    camera_config_t config = camera_config;
    config.frame_size = mode->size;
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cámara %s: %s", mode->name, esp_err_to_name(err));
        return false;
    }
    sensor_t *sensor = esp_camera_sensor_get();
    // Match Espressif's orientation for this sensor. A reflection changes ArUco bits.
    if (sensor && sensor->id.PID == OV3660_PID && sensor->set_vflip(sensor, 1) != 0) {
        ESP_LOGW(TAG, "No se pudo ajustar la orientación del OV3660");
    }
    active_mode = mode;
    return true;
}

static void set_mode(apriltag_detector_t *detector, const camera_mode_t *mode)
{
    const camera_mode_t *previous = active_mode;
    if (mode != previous) {
        active_mode = NULL;
        totals = (frame_stats_t){0};
        last_report = totals;
        stats_start_us = last_report_us = esp_timer_get_time();
        if (previous && esp_camera_deinit() != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo cerrar la cámara");
            return;
        }
        if (!start_camera(mode) && (!previous || !start_camera(previous))) {
            puts("Cámara inactiva. Reintenta con res 160x120 o res 320x240");
            return;
        }
        detector->quad_decimate = active_mode->decimate;
        stats_start_us = last_report_us = esp_timer_get_time();
    }
    printf("res %s\n", active_mode->name);
}

static void print_stats(const frame_stats_t *baseline, int64_t elapsed_us)
{
    unsigned frames = totals.frames - baseline->frames;
    printf("res=%s fps=%.2f detector_ms=%.2f con_id=%u procesados=%u candidatos=%u detalle=%s\n",
           active_mode ? active_mode->name : "inactiva",
           elapsed_us > 0 ? frames * 1e6 / elapsed_us : 0.0,
           frames ? (totals.detect_us - baseline->detect_us) / (1000.0 * frames) : 0.0,
           totals.with_id - baseline->with_id, frames, totals.quads - baseline->quads,
           detailed ? "on" : "off");
}

static void handle_command(apriltag_detector_t *detector, const char *line)
{
    if (strncmp(line, "res ", 4) == 0) {
        for (size_t i = 0; i < sizeof(modes) / sizeof(modes[0]); ++i) {
            if (strcmp(line + 4, modes[i].name) == 0) {
                set_mode(detector, &modes[i]);
                return;
            }
        }
    } else if (strcmp(line, "foto") == 0 || strcmp(line, "foto sd") == 0) {
        if (active_mode) {
            photo_requested = true;
            copy_to_sd = strcmp(line, "foto sd") == 0;
        } else {
            puts("foto error cámara inactiva");
        }
        return;
    } else if (strcmp(line, "estado") == 0) {
        print_stats(&(frame_stats_t){0}, esp_timer_get_time() - stats_start_us);
        return;
    } else if (strcmp(line, "detalle on") == 0 || strcmp(line, "detalle off") == 0) {
        detailed = strcmp(line, "detalle on") == 0;
        puts(line);
        return;
    }
    puts("Comandos: res 160x120 | res 320x240 | estado | foto | foto sd | detalle on | detalle off");
}

static void poll_console(apriltag_detector_t *detector)
{
    static char line[32];
    static size_t used;
    static bool invalid;
    char input[64];
    int count = usb_serial_jtag_read_bytes(input, sizeof(input), 0);
    for (int i = 0; i < count; ++i) {
        char c = input[i];
        if (c == '\n' || c == '\r') {
            if (invalid) {
                puts("Comando inválido");
            } else if (used) {
                line[used] = '\0';
                handle_command(detector, line);
            }
            used = 0;
            invalid = false;
        } else if (c == '\b' || c == 127) {
            if (used) {
                --used;
            }
        } else if (c >= ' ' && c <= '~' && used < sizeof(line) - 1) {
            line[used++] = c;
        } else {
            invalid = true;
        }
    }
}

void app_main(void)
{
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0) {
        ESP_LOGE(TAG, "Se requiere PSRAM octal");
        return;
    }
    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    usb_serial_jtag_vfs_use_driver();

    apriltag_detector_t *detector = apriltag_detector_create();
    apriltag_family_t *family = ARUCO_CREATE();
    // Keep the camera driver above the detector in the scheduler.
    vTaskPrioritySet(NULL, DETECTION_PRIORITY);
    // AprilTag recursively sorts the points of each candidate contour.
    // Each active sort level reserves a 256-point buffer on the worker stack.
    esp_pthread_cfg_t worker = esp_pthread_get_default_config();
    worker.stack_size = 48 * 1024;
    worker.prio = DETECTION_PRIORITY;
    worker.thread_name = "aruco";
    ESP_ERROR_CHECK(esp_pthread_set_cfg(&worker));
    detector->nthreads = CONFIG_FREERTOS_NUMBER_OF_CORES;
    detector->refine_edges = true;
    apriltag_detector_add_family_bits(detector, family, family->h >= 3 ? 1 : 0);
    set_mode(detector, &modes[0]);

    for (unsigned frame = 1; ; ++frame) {
        int64_t now = esp_timer_get_time();
        if (now - last_report_us >= report_interval_us) {
            print_stats(&last_report, now - last_report_us);
            last_report = totals;
            last_report_us = now;
        }
        poll_console(detector);
        bool take_photo = photo_requested;
        photo_requested = false;
        if (!active_mode) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        camera_fb_t *buffer = esp_camera_fb_get();
        if (!buffer) {
            if (take_photo) puts("foto error captura fallida");
            ESP_LOGW(TAG, "Falló la captura");
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        if (buffer->format != PIXFORMAT_GRAYSCALE ||
            buffer->width != resolution[active_mode->size].width ||
            buffer->height != resolution[active_mode->size].height ||
            buffer->len != buffer->width * buffer->height) {
            if (take_photo) puts("foto error formato inesperado");
            ESP_LOGW(TAG, "Captura inesperada: %zux%zu, %zu bytes, formato %d",
                     buffer->width, buffer->height, buffer->len, buffer->format);
            esp_camera_fb_return(buffer);
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        image_u8_t image = {
            .width = buffer->width, .height = buffer->height,
            .stride = buffer->width, .buf = buffer->buf,
        };
        int64_t start = esp_timer_get_time();
        zarray_t *detections = apriltag_detector_detect(detector, &image);
        if (!detector->wp && detector->nthreads > 1) {
            ESP_LOGW(TAG, "Detector en un núcleo por falta de recursos");
            apriltag_detections_destroy(detections);
            detector->nthreads = 1;
            detections = apriltag_detector_detect(detector, &image);
        }
        int64_t detect_us = esp_timer_get_time() - start;
        if (!detections) {
            esp_camera_fb_return(buffer);
            if (take_photo) puts("foto error fallo de detección");
            ESP_LOGW(TAG, "Falló el detector");
            continue;
        }
        if (!take_photo) {
            esp_camera_fb_return(buffer);
        }
        totals.detect_us += detect_us;
        ++totals.frames;
        totals.quads += detector->nquads;
        int count = zarray_size(detections);
        bool accepted = false;
        for (int i = 0; i < count; ++i) {
            apriltag_detection_t *detection;
            zarray_get(detections, i, &detection);
            if (detection->hamming == 0 || detection->decision_margin >= min_corrected_margin) {
                report_detection(detection, frame, take_photo ? &image : NULL);
                accepted = true;
            }
        }
        totals.with_id += accepted;
        apriltag_detections_destroy(detections);
        if (take_photo) {
            send_photo(buffer, frame, copy_to_sd);
            esp_camera_fb_return(buffer);
        }
    }
}
