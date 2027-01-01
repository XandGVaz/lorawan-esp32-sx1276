#pragma once

/**
 * @file framework.h
 * @brief Framework of the project, detected at compile time: Arduino or ESP-IDF. It defines the SPI handler of the constructor.
 */

// ARDUINO first: Arduino-ESP32 runs on top of ESP-IDF and defines both macros
#if defined(ARDUINO)

#define LORAWAN_FRAMEWORK_ARDUINO 1  ///< 1 when the project uses the Arduino framework
#define LORAWAN_FRAMEWORK_ESPIDF 0   ///< 1 when the project uses only ESP-IDF

#include <Arduino.h>
#include <SPI.h>

/** @brief SPI handler of the framework: SPIClass in Arduino, spi_device_handle_t in ESP-IDF. */
using LoRaWANSpiHandler = SPIClass;

#elif defined(ESP_PLATFORM)

#define LORAWAN_FRAMEWORK_ARDUINO 0
#define LORAWAN_FRAMEWORK_ESPIDF 1

#include <driver/spi_master.h>
#include <sdkconfig.h>

// The default of ESP-IDF is 100 Hz: a 10 ms tick is too long to open the RX windows in time
#if CONFIG_FREERTOS_HZ < 1000
#error "This library needs a 1 ms FreeRTOS tick: set CONFIG_FREERTOS_HZ=1000 in sdkconfig.defaults and delete the old sdkconfig file"
#endif

using LoRaWANSpiHandler = spi_device_handle_t;

#else
#error "Unsupported framework: use Arduino-ESP32 (framework = arduino) or ESP-IDF (framework = espidf)"
#endif
