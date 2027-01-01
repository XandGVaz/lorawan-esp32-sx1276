# ESP-IDF component, for projects built with idf.py. PlatformIO does not use this file: it reads library.json

idf_component_register(
    SRCS "src/LoRaWAN.cpp" "src/hal_espidf.cpp"
    INCLUDE_DIRS "include"
    REQUIRES driver
    PRIV_REQUIRES esp_timer
)

# ESP-IDF first reads this file only to find the dependencies, and that step cannot download anything
if(CMAKE_BUILD_EARLY_EXPANSION)
    return()
endif()

# MCCI LMIC 5.0.1, by commit. To build offline: -DFETCHCONTENT_SOURCE_DIR_LORAWAN_LMIC=<folder of LMIC>
include(FetchContent)
FetchContent_Declare(
    lorawan_lmic
    URL https://github.com/mcci-catena/arduino-lmic/archive/de27e2713572dad41dea382e6e234435017cc5b4.tar.gz
)
FetchContent_MakeAvailable(lorawan_lmic)

# Without src/hal, which needs Arduino: src/hal_espidf.cpp replaces it
file(GLOB_RECURSE lmic_sources
    "${lorawan_lmic_SOURCE_DIR}/src/lmic/*.c"
    "${lorawan_lmic_SOURCE_DIR}/src/aes/*.c"
    "${lorawan_lmic_SOURCE_DIR}/src/aes/*.cpp"
)
target_sources(${COMPONENT_LIB} PRIVATE ${lmic_sources})
target_include_directories(${COMPONENT_LIB} PUBLIC "${lorawan_lmic_SOURCE_DIR}/src")

# The warnings of ESP-IDF are errors, and the code of LMIC is not ours
set_source_files_properties(${lmic_sources} PROPERTIES COMPILE_OPTIONS "-w")

# The only region and radio of the library. PUBLIC: LoRaWAN.h includes the headers of LMIC
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    ARDUINO_LMIC_PROJECT_CONFIG_H_SUPPRESS
    CFG_au915=1
    CFG_sx1276_radio=1
    LMIC_USE_INTERRUPTS
)

# Options of menuconfig (see Kconfig), with the names of include/config.h
foreach(option
    LORA_MOSI LORA_MISO LORA_SCK LORA_SS LORA_RST LORA_DIO0 LORA_DIO1 LORA_DIO2
    LORAWAN_ASYNC_COMMAND_QUEUE_LENGTH LORAWAN_ASYNC_COMMAND_TIMEOUT_MS
    LORAWAN_ASYNC_RADIO_STACK_SIZE LORAWAN_ASYNC_RADIO_PRIORITY LORAWAN_ASYNC_RADIO_CORE
    LORAWAN_ASYNC_DOWNLINK_QUEUE_LENGTH LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS
    LORAWAN_ASYNC_DISPATCH_STACK_SIZE LORAWAN_ASYNC_DISPATCH_PRIORITY LORAWAN_ASYNC_DISPATCH_CORE
)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC ${option}=${CONFIG_${option}})
endforeach()

if(CONFIG_LORAWAN_SPI2_HOST)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC LORAWAN_SPI_HOST=SPI2_HOST)
else()
    target_compile_definitions(${COMPONENT_LIB} PUBLIC LORAWAN_SPI_HOST=SPI3_HOST)
endif()

if(CONFIG_LORAWAN_DWELL_TIME)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC LORAWAN_DWELL_TIME=true)
else()
    target_compile_definitions(${COMPONENT_LIB} PUBLIC LORAWAN_DWELL_TIME=false)
endif()
