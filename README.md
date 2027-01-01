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
| Framework | Arduino, with PlatformIO; ESP-IDF, with `idf.py` or PlatformIO | Detected at compile time. Tested builds: `espressif32 @ 6.7.0`, ESP-IDF 5.2.1 and 5.5 |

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

In `main/idf_component.yml` of your project:

```yaml
dependencies:
  lorawan-esp32-sx1276:
    git: https://github.com/XandGVaz/lorawan-esp32-sx1276.git
```

In `sdkconfig.defaults`:

```text
CONFIG_FREERTOS_HZ=1000
```

The build fails without this line: the default tick of 10 ms is too long to open the RX windows in time. Then:

```bash
idf.py set-target esp32
idf.py build flash monitor
```

ESP-IDF also works inside PlatformIO: use the `platformio.ini` above with `framework = espidf`, and the same `sdkconfig.defaults`.

## Quick start

Start from an example: put your keys in its `main.cpp`, build and flash. **Never commit real keys.**

With Arduino, `basic_otaa` is the simplest one:

```bash
pio run -d examples -e basic_otaa -t upload -t monitor
```

| Example | Shows |
| --- | --- |
| [`basic_otaa`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/basic_otaa) | Join, periodic uplink and downlink callback |
| [`confirmed_uplink`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/confirmed_uplink) | ACK, number of transmissions, RSSI and SNR |
| [`deep_sleep`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/deep_sleep) | One uplink per wake up, without joining again |
| [`runtime_settings`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/runtime_settings) | Sub-band, data rate, power and ADR changed by a downlink |
| [`freertos_tasks`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/freertos_tasks) | Synchronous mode with your own radio task and queues |
| [`async_mode`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/async_mode) | Asynchronous mode: several tasks send uplinks, and the callback sends another |

With ESP-IDF, each example is a separate project:

| Example | Shows | Build |
| --- | --- | --- |
| [`espidf_otaa`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/espidf_otaa) | The same as `basic_otaa`, in PlatformIO | `pio run -d examples/espidf_otaa` |
| [`idf_component`](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples/idf_component) | Native project, in the asynchronous mode | `idf.py -C examples/idf_component build` |

## Configuration

- **At compile time**: pins, dwell time, and tasks of the asynchronous mode. Use `build_flags` in PlatformIO or `menuconfig` in `idf.py`. The default pins are the ones of the Heltec WiFi LoRa 32 V2.
- **At run time**: keys, sub-band, data rate, power, ADR, confirmed uplinks and FPort, with the methods of the class.

**[All the settings](CONFIGURATION.md)**: defaults, when each one takes effect, and the SPI handler of each framework.

## Network server

Match these on the network server (ChirpStack, The Things Stack and others):

- **Region**: AU915, with the sub-band of `setSubBand()`. Sub-band 2 is channels 8 to 15 and 65.
- **Activation**: OTAA.
- **MAC version**: LoRaWAN 1.0.3, needed for the clock sync.
- **RX2**: 923.3 MHz, DR8.
- **Dwell time**: the same as `LORAWAN_DWELL_TIME`.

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

- Create only one `LoRaWAN` object: LMIC and the saved session are global.
- Call `setKeys()`, `setSubBand()` and `setRadioCommunicationPins()` before `configure()`.
- If several tasks send uplinks, use `uplink(fPort, data, size)`. `setFPort()` and `setPacketSize()` are shared by all of them.
- The session is kept in deep sleep, but not after a power-off.
- Check the result of `iniciateJoin()`. A failed join is not retried in background: call it again after a delay.
- An uplink is dropped, with an error in the log, while the device is not joined.

**Each mode has its own rules too**, such as what the callback may do: see them in [the architecture](docs/architecture.md).

## Contributing

Contributions are welcome: bug reports, fixes, examples, documentation and tests on other boards. The `main` branch does not accept direct commits, so every change goes through a pull request. See [CONTRIBUTING.md](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/CONTRIBUTING.md).

## License

[MIT](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/LICENSE). MCCI LMIC, installed as a dependency, has its own MIT license.
