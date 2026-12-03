idf_component_register(SRCS "robot.c" "seguimiento.c"
                       PRIV_REQUIRES apriltag esp_driver_gpio esp_driver_ledc esp_driver_usb_serial_jtag
                                     esp_timer heap nvs_flash pthread vfs)
