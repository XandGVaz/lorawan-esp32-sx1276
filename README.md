# LoRaWAN for ESP32 + SX1276 (AU915)

[![Build](https://github.com/XandGVaz/lorawan-esp32-sx1276/actions/workflows/build.yml/badge.svg?branch=main)](https://github.com/XandGVaz/lorawan-esp32-sx1276/actions/workflows/build.yml)

A LoRaWAN Class A device library for the **ESP32** with a **Semtech SX1276** radio, adapted to the **AU915** region. It wraps [MCCI LMIC](https://github.com/mcci-catena/arduino-lmic) 5.0.1 in one C++ class, `LoRaWAN`.

[API reference](https://xandgvaz.github.io/lorawan-esp32-sx1276/) | [Examples](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples) | [Contributing](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/CONTRIBUTING.md)

## Supported hardware and region

| Item | Supported | Notes |
| --- | --- | --- |
| Microcontroller | ESP32 | Uses ESP32 RTC memory, deep sleep and FreeRTOS |
| Radio | SX1276 | The build fails without `CFG_sx1276_radio` |
| Region | AU915 | The build fails without `CFG_au915` |
| Framework | Arduino, with PlatformIO; ESP-IDF, with `idf.py` or PlatformIO | Detected at compile time; the build fails with any other. Built with `espressif32 @ 6.7.0` and ESP-IDF 5.2.1 |

**Other regions do not work by changing a flag.** The sub-bands, the RX2 window (923.3 MHz, DR8), the dwell time handling and the data rate limits are written for AU915.

The Arduino IDE is not supported: the region, the radio and the pins are build flags.

## Features

- OTAA join, with the session kept in RTC memory: the device does not join again after deep sleep
- Confirmed and unconfirmed uplinks, with the number of transmissions until the ACK
- Downlink callback, with RSSI and SNR of the last downlink
- System clock synced from the network (`DeviceTimeReq`, LoRaWAN 1.0.3)
- ADR, with the data rate and power kept in deep sleep
- Choice of the AU915 sub-band
- Two modes, chosen in the constructor: synchronous (default, blocking) and asynchronous (the library creates its own tasks and queues)
- Arduino or ESP-IDF, detected at compile time, with the SPI handler of each one
- SX1276 in Sleep or Standby while the ESP32 is in deep sleep

## Installation

### With PlatformIO

In `platformio.ini`:

```ini
[env:esp32]
platform = espressif32 @ 6.7.0
board = heltec_wifi_lora_32_V2
framework = arduino
lib_deps =
    https://github.com/XandGVaz/lorawan-esp32-sx1276.git
build_flags =
    -D ARDUINO_LMIC_PROJECT_CONFIG_H_SUPPRESS
    -D CFG_au915=1
    -D CFG_sx1276_radio=1
    -D LMIC_USE_INTERRUPTS
```

MCCI LMIC is installed automatically.

### With ESP-IDF (idf.py)

The library is also a native ESP-IDF component, without PlatformIO and without build flags. In `main/idf_component.yml` of your project:

```yaml
dependencies:
  lorawan-esp32-sx1276:
    git: https://github.com/XandGVaz/lorawan-esp32-sx1276.git
```

In `sdkconfig.defaults`:

```text
CONFIG_FREERTOS_HZ=1000
```

The default tick of ESP-IDF, 10 ms, is too long to open the RX windows in time, so the build fails without this line. Then:

```bash
idf.py set-target esp32
idf.py menuconfig   # optional: pins, dwell time and tasks, in "Component config"
idf.py build flash monitor
```

The region, the radio and MCCI LMIC are set up by the component. The [`idf_component`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/idf_component) example is a complete project.

ESP-IDF also works inside PlatformIO: use the `platformio.ini` above with `framework = espidf`, and the same `sdkconfig.defaults`.

### SPI handler

The library detects the framework at compile time, and the constructor takes the SPI handler of that framework:

| Framework | SPI handler | Example |
| --- | --- | --- |
| Arduino | `SPIClass*` | `static LoRaWAN Device(&SPI);` |
| ESP-IDF | `spi_device_handle_t*` | `static spi_device_handle_t RadioSpi = NULL;`<br>`static LoRaWAN Device(&RadioSpi);` |

In ESP-IDF, if the handle is `NULL`, `configure()` starts the SPI bus and creates the device. If your application already created the device, the library uses it: it needs SPI mode 0, `LORA_SS` as the chip select and a bus with DMA.

All the other methods are the same in both frameworks.

## Quick start

```cpp
#include <Arduino.h>
#include <SPI.h>
#include "LoRaWAN.h"

static const uint8_t AppEui[8] = {0};   // least significant byte first
static const uint8_t DevEui[8] = {0};   // least significant byte first
static const uint8_t AppKey[16] = {0};  // most significant byte first

static LoRaWAN Device(&SPI);

void setup() {
    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setFPort(1);
    Device.setPacketSize(sizeof(uint32_t));

    // A failed join is not retried by the library
    while (!Device.configure(DR_SF10, 14) || !Device.iniciateJoin()) {
        delay(60000);
    }
}

void loop() {
    static unsigned long lastUplink = 0;

    Device.loop();

    if (Device.isConnected() && Device.isTxReady() && millis() - lastUplink >= 60000) {
        lastUplink = millis();
        const uint32_t uptimeMs = millis();
        Device.uplink(reinterpret_cast<const uint8_t*>(&uptimeMs));
    }

    delay(1);
}
```

For a complete program, with logs and a downlink callback, start from the simplest example: [`basic_otaa`](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/examples/basic_otaa/main.cpp). See [Examples](#examples) to build it and for the others.

## Configuration

### Compile time

Set these in `build_flags`. With `idf.py`, use `menuconfig` instead: the options have the same names, and the required ones are already set. Changing any of them requires building and flashing again.

| Flag | Required | Default | Meaning |
| --- | --- | --- | --- |
| `ARDUINO_LMIC_PROJECT_CONFIG_H_SUPPRESS` | Yes | - | Makes LMIC use these flags instead of its own file, which selects US915 |
| `CFG_au915=1` | Yes | - | Region |
| `CFG_sx1276_radio=1` | Yes | - | Radio |
| `LMIC_USE_INTERRUPTS` | Recommended | Off | Reads the DIO pins by interrupt; the library is used with it on |
| `LORA_SS`, `LORA_RST` | If your board differs | 18, 14 | Chip select and reset |
| `LORA_DIO0`, `LORA_DIO1`, `LORA_DIO2` | If your board differs | 26, 35, 34 | Radio interrupt pins |
| `LORA_MOSI`, `LORA_MISO`, `LORA_SCK` | If your board differs | 27, 19, 5 | SPI pins; can also be set at run time |
| `LORAWAN_SPI_HOST` | No | `SPI3_HOST` | ESP-IDF only: SPI bus that the library starts |
| `LORAWAN_DWELL_TIME` | No | `false` | 400 ms uplink dwell time; **must match the network server** |

These flags are only for the asynchronous mode, and all of them are optional:

| Flag | Default | Meaning |
| --- | --- | --- |
| `LORAWAN_ASYNC_COMMAND_QUEUE_LENGTH` | 4 | Commands waiting for the radio task |
| `LORAWAN_ASYNC_COMMAND_TIMEOUT_MS` | 1000 | Longest wait of `uplink()` for a free place in the command queue |
| `LORAWAN_ASYNC_RADIO_STACK_SIZE` | 4096 | Stack of the radio task, in bytes |
| `LORAWAN_ASYNC_RADIO_PRIORITY` | 4 | Priority of the radio task |
| `LORAWAN_ASYNC_RADIO_CORE` | 1 | Core of the radio task |
| `LORAWAN_ASYNC_DOWNLINK_QUEUE_LENGTH` | 4 | Downlinks waiting for the callback |
| `LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS` | 2000 | Longest wait for the pending callbacks before deep sleep |
| `LORAWAN_ASYNC_DISPATCH_STACK_SIZE` | 4096 | Stack of the dispatch task, which runs your callback |
| `LORAWAN_ASYNC_DISPATCH_PRIORITY` | 2 | Priority of the dispatch task |
| `LORAWAN_ASYNC_DISPATCH_CORE` | 1 | Core of the dispatch task |

The default pins are the ones of the Heltec WiFi LoRa 32 V2.

These values are fixed in the source code: RX2 at 923.3 MHz with DR8, clock error of 1%, and FPort 222 for the clock sync uplink.

### Run time

Call these methods from your code. No new build is needed if the values come from a downlink, from flash or from any other source.

| Setting | Method | Default | When it takes effect |
| --- | --- | --- | --- |
| Synchronous or asynchronous mode | Constructor | `Mode::SYNC` | For the life of the object |
| AppEUI, DevEUI, AppKey | `setKeys()` | None, required | Next join |
| MISO, MOSI, SCK | `setRadioCommunicationPins()` | `LORA_*` flags | Next `configure()` |
| AU915 sub-band (1 to 8) | `setSubBand()` | 2 | Next `configure()` |
| Data rate (`DR_SF12` to `DR_SF7`) | `configure()` | `DR_SF7` | Immediately |
| Transmission power, in dBm | `configure()` | 14 | Immediately |
| ADR | `configure()` | Off | Immediately |
| Link check | `configure()` | Off | Until the join, which turns it off |
| Clock sync interval, in seconds | `configure()` | 86400 | Next `iniciateJoin()` |
| Confirmed uplinks | `setConfirmedMode()` | Off | Next uplink |
| FPort (1 to 221) | `setFPort()` | None, required | Next uplink |
| Payload size, in bytes | `setPacketSize()` | 128 | Next uplink |
| FPort and size of one uplink | `uplink(fPort, data, size)` | - | That uplink |
| Downlink callback | `setCallback()` | None | Next downlink |
| Sleep time and radio mode in sleep | `sleepDevice()` | No timer, radio in Sleep | Immediately |

`setRadioCommunicationPins()` also takes the SS pin, but LMIC reads it only from `LORA_SS`: use the same value in both.

To change the radio settings of a running device, save them, sleep with `sleepDevice()` and pass them to `configure()` after the wake up, as in the `runtime_settings` example.

## Network server

Match these on the network server (ChirpStack, The Things Stack and others):

- **Region**: AU915, with the sub-band of `setSubBand()`. Sub-band 2 is channels 8 to 15 and 65.
- **Activation**: OTAA.
- **MAC version**: LoRaWAN 1.0.3, needed for the clock sync.
- **RX2**: 923.3 MHz, DR8.
- **Dwell time**: the same as `LORAWAN_DWELL_TIME`.

## Examples

Each example is an environment of `examples/platformio.ini`. Put your keys in its `main.cpp`, then:

```bash
pio run -d examples -e basic_otaa -t upload -t monitor
```

| Example | Shows |
| --- | --- |
| `basic_otaa` | Join, periodic uplink and downlink callback |
| `confirmed_uplink` | ACK, number of transmissions, RSSI and SNR |
| `deep_sleep` | One uplink per wake up, without joining again |
| `runtime_settings` | Sub-band, data rate, power and ADR changed by a downlink |
| `freertos_tasks` | Synchronous mode with your own radio task and queues |
| `async_mode` | Asynchronous mode: several tasks send uplinks, and the callback sends another |

The ESP-IDF examples are separate projects:

| Example | Shows | Build |
| --- | --- | --- |
| `espidf_otaa` | `basic_otaa` with ESP-IDF in PlatformIO | `pio run -d examples/espidf_otaa` |
| `idf_component` | Native ESP-IDF project, in the asynchronous mode | `idf.py -C examples/idf_component build` |

**Never commit real keys.**

## Architecture

LMIC, the LoRaWAN stack below this library, is not thread-safe. The mode, chosen in the constructor, defines how your tasks share it:

```cpp
static LoRaWAN Device(&SPI);                         // synchronous (default)
static LoRaWAN Device(&SPI, LoRaWAN::Mode::ASYNC);   // asynchronous
```

- **Synchronous (default): blocking.** Each method runs LMIC in the task that called it, under a **recursive mutex**. While one task uses the library, the others wait, including during the whole join. Your application calls `loop()`.
- **Asynchronous.** The library creates a radio task, the only one that runs LMIC, and a task for your callback. `uplink()` only copies the packet to a queue. `configure()` and `iniciateJoin()` block only the task that called them.

Use the synchronous mode with one task, or to control the tasks yourself. Use the asynchronous mode when several tasks send uplinks or when the callback needs time.

**[Architecture in detail](docs/architecture.md)**: diagrams, comparison of the modes, and each step of an uplink.

## Rules of use

In both modes:

- Create only one `LoRaWAN` object: LMIC and the saved session are global.
- Call `setKeys()`, `setSubBand()` and `setRadioCommunicationPins()` before `configure()`.
- If several tasks send uplinks, use `uplink(fPort, data, size)`. `setFPort()` and `setPacketSize()` are shared by all of them.
- The session is kept in deep sleep, but not after a power-off.
- Check the result of `iniciateJoin()`. A failed join is not retried in background: call it again after a delay.
- An uplink is dropped, with an error in the log, while the device is not joined.

In the synchronous mode:

- Call `loop()` all the time, about every 1 ms.
- Check `isTxReady()` before `uplink()` in the task that calls `loop()`.
- Do not block in the downlink callback and do not call `uplink()` in it. Copy the data: the buffer is valid only during the call.

In the asynchronous mode:

- Do not call `loop()`: it does nothing outside the radio task.
- Call `configure()` and `iniciateJoin()` before the first `uplink()`.
- Do not give your tasks a higher priority than the radio task on the same core if they use the CPU for a long time.

## Contributing

Contributions are welcome: bug reports, fixes, examples, documentation and tests on other boards. The `main` branch does not accept direct commits, so every change goes through a pull request. See [CONTRIBUTING.md](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/CONTRIBUTING.md).

## License

[MIT](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/LICENSE). MCCI LMIC, installed as a dependency, has its own MIT license.
