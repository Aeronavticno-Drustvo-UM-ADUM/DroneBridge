# ADUM node identity and link reports (see adum_node.h).
idf_component_register(SRCS "adum_node.c" INCLUDE_DIRS "." REQUIRES driver esp_driver_usb_serial_jtag esp_timer nvs_flash fmav_c_lib_v2)
