# ADUM RTK rover output: GPS_RTCM_DATA (msg 233) from the radio -> reassembled raw RTCM3 on UART0 (see adum_rtk_rover.h).
idf_component_register(SRCS "adum_rtk_rover.c" "adum_rtcm_reasm.c" "adum_ubx.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_driver_uart esp_timer fmav_c_lib_v2 adum_rtk_base)
