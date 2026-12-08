# User C modules for our MicroPython (host/esp32/build.sh passes this as USER_C_MODULES).
add_library(usermod_cutter INTERFACE)
target_sources(usermod_cutter INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/cutter/modcutter.c
    ${CMAKE_CURRENT_LIST_DIR}/cutter/crash.c
    ${CMAKE_CURRENT_LIST_DIR}/../cutter/cutter.c
    ${CMAKE_CURRENT_LIST_DIR}/../harmony/harmony.c
    ${CMAKE_CURRENT_LIST_DIR}/../gen/gen.c
    ${CMAKE_CURRENT_LIST_DIR}/../gen/genlink.c
    ${CMAKE_CURRENT_LIST_DIR}/../../fw/scales.c
)
target_include_directories(usermod_cutter INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/../cutter
    ${CMAKE_CURRENT_LIST_DIR}/../harmony
    ${CMAKE_CURRENT_LIST_DIR}/../gen
)
# debug info (the ELF only, not the code): crash_decode.py names source lines
target_compile_options(usermod_cutter INTERFACE -g)
# the crash record: our hook runs first in every panic (esp/mpy/cutter/crash.c)
target_link_options(usermod_cutter INTERFACE "-Wl,--wrap=esp_panic_handler")
target_link_libraries(usermod INTERFACE usermod_cutter)
