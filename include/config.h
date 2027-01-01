#pragma once

/**
 * @file config.h
 * @brief Compile-time configuration: radio pins and AU915 dwell time.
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
