idf_component_register(
    SRCS
        "main.c"
        "rate.c"
        "eth_ts.c"
        "ptp_servo.c"
        "ptpv1.c"
        "media_clock.c"
        "mclk_hw.c"
        "jitterbuf.c"
        "audio_out.c"
        "usb_descriptors.c"
        "aoip_rx.c"
        "aoip_tx.c"
        "flows_client.c"
        "chan_resolve.c"
        "aoip_arc.c"
        "aoip_msg.c"
        "aoip_info.c"
        "reqlog.c"
        "aoip_mdns.c"
        "subscriber.c"
        "substore.c"
        "netcfg.c"
        "telem.c"
        "console.c"
        "web.c"
        "usbnic.c"
        "sync_led.c"
    INCLUDE_DIRS "."
    LDFRAGMENTS "linker.lf"
    EMBED_TXTFILES "web_page.html" "fw_sign_pub.pem"
    REQUIRES
        esp_eth esp_netif esp_timer esp_driver_i2s esp_driver_spi esp_driver_i2c esp_driver_gpio esp_driver_pcnt esp_driver_gptimer
        lwip mdns nvs_flash esp_hw_support driver console vfs esp_mm
        usb espressif__tinyusb
        esp_http_server app_update esp_app_format bootloader_support mbedtls spi_flash esp_partition
)

# Sample rate.
#
# One binary runs 48 and 96 kHz; the rate is latched at boot from NVS (set by
# the controller), default 96 kHz. Passing SAMPLE_RATE pins it instead:
#   idf.py -DSAMPLE_RATE=96000 build
if(DEFINED SAMPLE_RATE)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC AP_SAMPLE_RATE=${SAMPLE_RATE})
    message(STATUS "usb16: sample rate PINNED at ${SAMPLE_RATE} Hz")
else()
    message(STATUS "usb16: sample rate from NVS at boot, default 96 kHz")
endif()

# Update server the web page checks for new firmware (main/web.c): the first
# line of .secrets/update-url, e.g. https://reports.example.com. Without it
# the page still installs a .fw file chosen by hand.
set(update_url_file "${CMAKE_SOURCE_DIR}/.secrets/update-url")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${update_url_file}")
if(EXISTS "${update_url_file}")
    file(STRINGS "${update_url_file}" update_url LIMIT_COUNT 1)
    string(STRIP "${update_url}" update_url)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE AP_UPDATE_URL="${update_url}")
endif()
