#include "photo.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#include "driver/sdspi_host.h"
#include "driver/spi_master.h"
#include "driver/usb_serial_jtag.h"
#include "esp_crc.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

static bool write_pgm(const camera_fb_t *buffer, char path[24])
{
    static unsigned next_number = 1;
    int fd;
    do {
        snprintf(path, 24, "/sd/F%07u.PGM", next_number);
        next_number = next_number % 9999999 + 1;
        fd = open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
    } while (fd < 0 && errno == EEXIST);
    if (fd < 0) {
        return false;
    }
    char header[32];
    int len = snprintf(header, sizeof(header), "P5\n%zu %zu\n255\n", buffer->width, buffer->height);
    bool ok = write(fd, header, len) == len &&
              write(fd, buffer->buf, buffer->len) == (ssize_t)buffer->len;
    if (close(fd) != 0 || !ok) {
        unlink(path);
        return false;
    }
    return true;
}

static void save_to_sd(const camera_fb_t *buffer)
{
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    spi_bus_config_t bus = {
        .mosi_io_num = 9, .miso_io_num = 8, .sclk_io_num = 7,
        .quadwp_io_num = -1, .quadhd_io_num = -1,
    };
    esp_err_t err = spi_bus_initialize(host.slot, &bus, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        printf("foto sd Error SPI (%s)\n", esp_err_to_name(err));
        return;
    }
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = 21;
    slot.host_id = host.slot;
    esp_vfs_fat_sdmmc_mount_config_t mount = {.format_if_mount_failed = false, .max_files = 1};
    sdmmc_card_t *card;
    err = esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mount, &card);
    if (err == ESP_OK) {
        char path[24];
        bool saved = write_pgm(buffer, path);
        err = esp_vfs_fat_sdcard_unmount("/sd", card);
        if (saved && err == ESP_OK) {
            printf("foto sd Guardada en %s\n", path + 3);
        } else {
            puts("foto sd Error al guardar o cerrar la tarjeta");
        }
    } else {
        printf("foto sd Error al montar la tarjeta (%s)\n", esp_err_to_name(err));
    }
    spi_bus_free(host.slot);
}

// Keep photo packets line-oriented so logs and detections can share the port.
void send_photo(const camera_fb_t *buffer, unsigned frame, bool store_copy)
{
    if (store_copy) {
        save_to_sd(buffer);
    }
    static const char digits[] = "0123456789abcdef";
    enum { CHUNK = 96 };
    char line[1 + 2 * CHUNK + 1];
    printf("foto inicio %zu %zu %u %08lx\n", buffer->width, buffer->height, frame,
           (unsigned long)esp_crc32_le(0, buffer->buf, buffer->len));
    fflush(stdout);
    line[0] = '@';
    for (size_t offset = 0; offset < buffer->len; offset += CHUNK) {
        size_t count = buffer->len - offset;
        if (count > CHUNK) {
            count = CHUNK;
        }
        for (size_t i = 0; i < count; ++i) {
            uint8_t v = buffer->buf[offset + i];
            line[1 + 2*i] = digits[v >> 4];
            line[2 + 2*i] = digits[v & 15];
        }
        size_t length = 2 + 2 * count;
        line[length - 1] = '\n';
        if (usb_serial_jtag_write_bytes(line, length, pdMS_TO_TICKS(500)) != (int)length) {
            puts("foto error transferencia interrumpida");
            return;
        }
    }
    puts("foto fin");
}
