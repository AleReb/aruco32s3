idf_component_register(SRCS "main.c" "pose.c" "photo.c" "overlay.c"
                       PRIV_REQUIRES apriltag esp_timer esp_hw_support heap pthread esp_driver_usb_serial_jtag
                                     fatfs sdmmc esp_driver_spi esp_driver_sdspi)
