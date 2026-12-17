idf_component_register(SRCS "e220m30s.cpp"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES esp_driver_gpio)

if(CONFIG_IDF_TARGET_ESP32P4)
    # The pinned EspHal leaves the P4-only gpio_config_t::hys_ctrl_mode
    # zero-initialized. Keep the warning local to that source file.
    idf_component_get_property(radiolib_dir radiolib COMPONENT_DIR)
    set_property(SOURCE "${radiolib_dir}/src/hal/ESP-IDF/EspHal.cpp"
                 DIRECTORY "${radiolib_dir}" APPEND PROPERTY COMPILE_OPTIONS
                 "-Wno-error=missing-field-initializers")
endif()
