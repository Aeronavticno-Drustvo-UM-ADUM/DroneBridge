# ADUM RTK base task: configures a u-blox ZED-X20P over UART and watches its output (see adum_rtk_base.h).
idf_component_register(SRCS "adum_rtk_base.c" "adum_gnss_tunnel.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_driver_uart esp_driver_usb_serial_jtag esp_timer nvs_flash fmav_c_lib_v2)
