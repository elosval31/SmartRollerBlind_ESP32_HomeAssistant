function(pregenerate_web_asset asset)
    get_filename_component(asset_name "${asset}" NAME)
    execute_process(
        COMMAND "${CMAKE_COMMAND}"
            -D "DATA_FILE=${CMAKE_CURRENT_LIST_DIR}/${asset}"
            -D "SOURCE_FILE=${CMAKE_BINARY_DIR}/${asset_name}.S"
            -D "FILE_TYPE=BINARY"
            -P "${IDF_PATH}/tools/cmake/scripts/data_file_embed_asm.cmake"
        COMMAND_ERROR_IS_FATAL ANY
    )
endfunction()

pregenerate_web_asset("web/index.html")
pregenerate_web_asset("web/app.js")
pregenerate_web_asset("web/style.css")

idf_component_register(
    SRCS
        "main.c"
        "blind_config.c"
        "blind_controller.c"
        "buttons.c"
        "ha_mqtt.c"
        "motor.c"
        "network.c"
        "ota_update.c"
        "web_assets.c"
        "web_server.c"
    INCLUDE_DIRS "."
    EMBED_FILES
        "web/index.html"
        "web/app.js"
        "web/style.css"
    REQUIRES
        app_update
        driver
        esp_app_format
        esp_event
        esp_http_server
        esp_timer
        esp_wifi
        mqtt
        nvs_flash
    PRIV_REQUIRES
        mbedtls
)
