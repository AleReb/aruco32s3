idf_component_register(SRCS "main.c" "pose.c"
                       PRIV_REQUIRES apriltag esp_timer heap pthread esp_driver_usb_serial_jtag)
