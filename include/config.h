#pragma once

/**
 * @file config.h
 * @brief Compile-time configuration: radio pins, AU915 dwell time, and tasks and queues of the asynchronous mode.
 */

/*
    SX1276 pins, by default the ones of the Heltec WiFi LoRa 32 V2. Each default can be overridden
    at build time, e.g. -DLORA_SS=18 in build_flags
*/
#ifndef LORA_MOSI
#define LORA_MOSI 27  ///< SPI MOSI
#endif
#ifndef LORA_MISO
#define LORA_MISO 19  ///< SPI MISO
#endif
#ifndef LORA_SCK
#define LORA_SCK 5  ///< SPI clock
#endif
#ifndef LORA_SS
#define LORA_SS 18  ///< SPI chip select, read by LMIC
#endif
#ifndef LORAWAN_SPI_HOST
#define LORAWAN_SPI_HOST SPI3_HOST  ///< ESP-IDF only: SPI bus started by the library, the same one that Arduino uses by default
#endif
#ifndef LORA_RST
#define LORA_RST 14  ///< Radio reset
#endif
#ifndef LORA_DIO0
#define LORA_DIO0 26  ///< Radio interrupt: TX and RX done
#endif
#ifndef LORA_DIO1
#define LORA_DIO1 35  ///< Radio interrupt: RX timeout
#endif
#ifndef LORA_DIO2
#define LORA_DIO2 34  ///< Radio interrupt: not used by LoRa modulation
#endif

/*
    AU915 400 ms uplink dwell time (true on, false off). Off allows SF11 and SF12 and
    larger payloads per data rate; the network server must use the same setting
*/
#ifndef LORAWAN_DWELL_TIME
#define LORAWAN_DWELL_TIME false  ///< 400 ms uplink dwell time; must match the network server
#endif

#if LORAWAN_DWELL_TIME != false && LORAWAN_DWELL_TIME != true
#error "LORAWAN_DWELL_TIME must be true or false"
#endif

/*
    Asynchronous mode: queues and tasks created by the library. The synchronous mode does not use them
*/
#ifndef LORAWAN_ASYNC_COMMAND_QUEUE_LENGTH
#define LORAWAN_ASYNC_COMMAND_QUEUE_LENGTH 4  ///< Commands (uplinks, sleep) waiting for the radio task
#endif
#ifndef LORAWAN_ASYNC_COMMAND_TIMEOUT_MS
#define LORAWAN_ASYNC_COMMAND_TIMEOUT_MS 1000  ///< Longest wait of uplink() for a free place in the command queue
#endif
#ifndef LORAWAN_ASYNC_RADIO_STACK_SIZE
#define LORAWAN_ASYNC_RADIO_STACK_SIZE 4096  ///< Stack of the radio task, in bytes
#endif
#ifndef LORAWAN_ASYNC_RADIO_PRIORITY
#define LORAWAN_ASYNC_RADIO_PRIORITY 4  ///< Priority of the radio task; a low one makes the device miss RX windows
#endif
#ifndef LORAWAN_ASYNC_RADIO_CORE
#define LORAWAN_ASYNC_RADIO_CORE 1  ///< Core of the radio task
#endif
#ifndef LORAWAN_ASYNC_DOWNLINK_QUEUE_LENGTH
#define LORAWAN_ASYNC_DOWNLINK_QUEUE_LENGTH 4  ///< Downlinks waiting for the callback
#endif
#ifndef LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS
#define LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS 2000  ///< Longest wait for the pending callbacks before the deep sleep
#endif
#ifndef LORAWAN_ASYNC_DISPATCH_STACK_SIZE
#define LORAWAN_ASYNC_DISPATCH_STACK_SIZE 4096  ///< Stack of the dispatch task, which runs the downlink callback, in bytes
#endif
#ifndef LORAWAN_ASYNC_DISPATCH_PRIORITY
#define LORAWAN_ASYNC_DISPATCH_PRIORITY 2  ///< Priority of the dispatch task
#endif
#ifndef LORAWAN_ASYNC_DISPATCH_CORE
#define LORAWAN_ASYNC_DISPATCH_CORE 1  ///< Core of the dispatch task
#endif
