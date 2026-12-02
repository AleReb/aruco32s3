#include <math.h>
#include <stdio.h>

#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pthread.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pose.h"
#include ARUCO_HEADER

static const char *TAG = "aruco";
enum { IMAGE_WIDTH = 160, IMAGE_HEIGHT = 120, DETECTION_PRIORITY = 5 };

// Set to the measured outside width of the black square to enable XYZ.
static const double marker_side_mm = 0.0;
static const bool calibrated = false;
static const pose_intrinsics_t intrinsics = {
    .fx = 120.0, .fy = 120.0, .cx = 79.5, .cy = 59.5,
    .k1 = 0, .k2 = 0, .p1 = 0, .p2 = 0, .k3 = 0,
};

static const camera_config_t camera_config = {
    .pin_pwdn = -1, .pin_reset = -1,
    .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
    .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14,
    .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
    .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13,
    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
    .pixel_format = PIXFORMAT_GRAYSCALE,
    .frame_size = FRAMESIZE_QQVGA,
    .fb_count = 1, .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};

static void print_detection(const apriltag_detection_t *detection, unsigned frame)
{
    printf("{\"frame\":%u,\"id\":%d,\"margin\":%.2f,\"corners_px\":[",
           frame, detection->id, detection->decision_margin);
    for (int i = 0; i < 4; ++i) {
        printf("%s[%.3f,%.3f]", i ? "," : "",
               detection->p[i][0], detection->p[i][1]);
    }
    printf("]");

    marker_pose_t pose;
    if (marker_side_mm > 0 && marker_pose(detection, &intrinsics, marker_side_mm, &pose)) {
        printf(",\"xyz_mm\":[%.2f,%.2f,%.2f],\"pose\":\"%s\",\"rms_px\":%.3f",
               pose.xyz[0], pose.xyz[1], pose.xyz[2],
               calibrated ? "calibrada" : "estimada", pose.rms_px);
        if (isfinite(pose.second_rms_px)) {
            printf(",\"second_rms_px\":%.3f,\"ambiguous\":%s",
                   pose.second_rms_px,
                   pose.second_rms_px - pose.rms_px < 0.25 ? "true" : "false");
        }
    } else if (marker_side_mm > 0) {
        printf(",\"pose\":\"invalida\"");
    }
    puts("}");
}

void app_main(void)
{
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) == 0) {
        ESP_LOGE(TAG, "Se requiere PSRAM octal");
        return;
    }
    if (esp_camera_init(&camera_config) != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo inicializar la cámara");
        return;
    }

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
    // Limit contour workspace in the 8 MB PSRAM. Decode from the original frame.
    detector->quad_decimate = 1.5;
    detector->refine_edges = true;
    // Correct a single noisy cell when the dictionary has enough separation.
    apriltag_detector_add_family_bits(detector, family, family->h >= 3 ? 1 : 0);

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        ESP_LOGI(TAG, "Sensor PID 0x%x", (unsigned)sensor->id.PID);
    }
    ESP_LOGI(TAG, "%s | %dx%d | %d hilos | PSRAM libre %zu bytes",
             ARUCO_FAMILY_NAME, IMAGE_WIDTH, IMAGE_HEIGHT, detector->nthreads,
             heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    int64_t last_report_us = esp_timer_get_time();
    unsigned frames_processed = 0;
    unsigned markers_detected = 0;
    int64_t detection_total_us = 0;
    for (unsigned frame = 1; ; ++frame) {
        camera_fb_t *buffer = esp_camera_fb_get();
        if (!buffer) {
            ESP_LOGW(TAG, "Falló la captura");
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        if (buffer->format != PIXFORMAT_GRAYSCALE ||
            buffer->width != IMAGE_WIDTH || buffer->height != IMAGE_HEIGHT ||
            buffer->len != IMAGE_WIDTH * IMAGE_HEIGHT) {
            ESP_LOGW(TAG, "Captura inesperada: %zux%zu, %zu bytes, formato %d",
                     buffer->width, buffer->height, buffer->len, buffer->format);
            esp_camera_fb_return(buffer);
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }

        image_u8_t image = {
            .width = IMAGE_WIDTH, .height = IMAGE_HEIGHT,
            .stride = IMAGE_WIDTH, .buf = buffer->buf,
        };
        int64_t start_us = esp_timer_get_time();
        zarray_t *detections = apriltag_detector_detect(detector, &image);
        if (!detector->wp && detector->nthreads > 1) {
            ESP_LOGW(TAG, "Detector en un núcleo por falta de recursos");
            apriltag_detections_destroy(detections);
            detector->nthreads = 1;
            detections = apriltag_detector_detect(detector, &image);
        }
        esp_camera_fb_return(buffer);
        detection_total_us += esp_timer_get_time() - start_us;
        ++frames_processed;
        if (!detections) {
            ESP_LOGW(TAG, "Falló el detector");
        } else {
            for (int i = 0; i < zarray_size(detections); ++i) {
                apriltag_detection_t *detection;
                zarray_get(detections, i, &detection);
                print_detection(detection, frame);
            }
            markers_detected += zarray_size(detections);
            apriltag_detections_destroy(detections);
        }
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_report_us >= 5000000) {
            ESP_LOGI(TAG, "%.2f FPS | %u ArUcos en %u cuadros | detección media %.0f ms | mínimo PSRAM libre %zu bytes",
                     frames_processed * 1000000.0 / (now_us - last_report_us),
                     markers_detected, frames_processed,
                     detection_total_us / (1000.0 * frames_processed),
                     heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM));
            last_report_us = now_us;
            frames_processed = 0;
            markers_detected = 0;
            detection_total_us = 0;
        }
        vTaskDelay(1);
    }
}
