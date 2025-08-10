cmake_minimum_required(VERSION 3.13...3.30)
set(PICO_BOARD pico)

include(pico_sdk_import.cmake)
project(my_project C CXX ASM)
pico_sdk_init()

add_executable(PicoTest source.cc)
 
# Link the Project to an extra library (pico_stdlib)
target_link_libraries(PicoTest
    pico_stdlib
    hardware_adc
    hardware_pwm
    hardware_timer
)
target_compile_features(PicoTest PUBLIC c_std_11 cxx_std_23)
# Enable USB, UART output
pico_enable_stdio_usb(PicoTest 1)
pico_enable_stdio_uart(PicoTest 1)
pico_add_extra_outputs(PicoTest)