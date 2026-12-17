# The app component: IDF glue in src/ plus the hardware-free core in core/
# (the same sources the host tests build) and the shared protocol headers.
idf_component_register(
    SRCS
        "main.c"
        "can_bus.c"
        "pi_link.c"
        "io.c"
        "imu.c"
        "../core/src/battery.c"
        "../core/src/bridge.c"
        "../core/src/joint_map.c"
        "../core/src/lsm6dsv.c"
    INCLUDE_DIRS
        "."
        "../core/include"
        "../../common/include"
    PRIV_REQUIRES
        driver
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_usb_serial_jtag
        esp_timer
        freertos
        log
)

# Same strictness as the core's host build: zero warnings.
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wall -Wextra -Werror -Wshadow -Wdouble-promotion)
