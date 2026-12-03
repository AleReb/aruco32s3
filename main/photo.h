#pragma once

#include <stdbool.h>
#include "esp_camera.h"
#include "apriltag.h"

void mark_photo(image_u8_t *image, const apriltag_detection_t *detection, double z_mm);
void send_photo(const camera_fb_t *buffer, unsigned frame, bool store_copy);
