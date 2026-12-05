# Main component. The ESKF sources are shared with the host simulator
# (tools/eskf_sim.py) and live in ../estimator.
idf_component_register(
    SRCS
        "main.c"
        "icm45686.c"
        "usb_hid.c"
    INCLUDE_DIRS
        "."
    REQUIRES
        driver
        esp_timer
        esp_tinyusb
)

# Estimator sources (pure C99, no dynamic allocation).
target_sources(${COMPONENT_LIB} PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/../estimator/eskf.c")
target_include_directories(${COMPONENT_LIB} PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}/../estimator")
