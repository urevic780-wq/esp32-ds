idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_wifi esp_http_server nvs_flash esp_timer)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error)

