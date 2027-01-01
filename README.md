# LoRaWAN for ESP32 + SX1276 (AU915)

A LoRaWAN Class A device library for the **ESP32** with a **Semtech SX1276** radio, adapted to the **AU915** region. It wraps [MCCI LMIC](https://github.com/mcci-catena/arduino-lmic) 5.0.1 in one C++ class, `LoRaWAN`.

[API reference](https://xandgvaz.github.io/lorawan-esp32-sx1276/) | [Examples](https://github.com/XandGVaz/lorawan-esp32-sx1276/tree/main/examples) | [Contributing](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/CONTRIBUTING.md)

## Supported hardware and region

| Item | Supported | Notes |
| --- | --- | --- |
| Microcontroller | ESP32 | Uses ESP32 RTC memory, deep sleep and FreeRTOS |
| Radio | SX1276 | The build fails without `CFG_sx1276_radio` |
| Region | AU915 | The build fails without `CFG_au915` |
| Framework | Arduino, with PlatformIO | The examples are built with `espressif32 @ 6.7.0` |

**Other regions do not work by changing a flag.** The sub-bands, the RX2 window (923.3 MHz, DR8), the dwell time handling and the data rate limits are written for AU915.

The Arduino IDE is not supported: the region, the radio and the pins are build flags.

## Features

- OTAA join, with the session kept in RTC memory: the device does not join again after deep sleep
- Confirmed and unconfirmed uplinks, with the number of transmissions until the ACK
- Downlink callback, with RSSI and SNR of the last downlink
- System clock synced from the network (`DeviceTimeReq`, LoRaWAN 1.0.3)
- ADR, with the data rate and power kept in deep sleep
- Choice of the AU915 sub-band
- SX1276 in Sleep or Standby while the ESP32 is in deep sleep

## Installation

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

## Configuration

### Compile time

Set these in `build_flags`. Changing any of them requires building and flashing again.

| Flag | Required | Default | Meaning |
| --- | --- | --- | --- |
| `ARDUINO_LMIC_PROJECT_CONFIG_H_SUPPRESS` | Yes | - | Makes LMIC use these flags instead of its own file, which selects US915 |
| `CFG_au915=1` | Yes | - | Region |
| `CFG_sx1276_radio=1` | Yes | - | Radio |
| `LMIC_USE_INTERRUPTS` | Recommended | Off | Reads the DIO pins by interrupt; the library is used with it on |
| `LORA_SS`, `LORA_RST` | If your board differs | 18, 14 | Chip select and reset |
| `LORA_DIO0`, `LORA_DIO1`, `LORA_DIO2` | If your board differs | 26, 35, 34 | Radio interrupt pins |
| `LORA_MOSI`, `LORA_MISO`, `LORA_SCK` | If your board differs | 27, 19, 5 | SPI pins; can also be set at run time |
| `LORAWAN_DWELL_TIME` | No | `false` | 400 ms uplink dwell time; **must match the network server** |

The default pins are the ones of the Heltec WiFi LoRa 32 V2.

These values are fixed in the source code: RX2 at 923.3 MHz with DR8, clock error of 1%, and FPort 222 for the clock sync uplink.

### Run time

Call these methods from your code. No new build is needed if the values come from a downlink, from flash or from any other source.

| Setting | Method | Default | When it takes effect |
| --- | --- | --- | --- |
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
| `freertos_tasks` | One task for the radio and queues for the others |

**Never commit real keys.**

## Rules of use

- Create only one `LoRaWAN` object: LMIC and the saved session are global.
- Call `loop()` all the time, about every 1 ms. A delay makes the device miss the RX windows.
- Check `isTxReady()` before `uplink()` in the task that calls `loop()`. Otherwise `uplink()` waits for events that nobody processes.
- Do not block in the downlink callback, and copy the data: the buffer is valid only during the call.
- `iniciateJoin()` blocks until the join succeeds or all the attempts fail.
- The session is kept in deep sleep, but not after a power-off.

## Contributing

Contributions are welcome: bug reports, fixes, examples, documentation and tests on other boards. The `main` branch does not accept direct commits, so every change goes through a pull request. See [CONTRIBUTING.md](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/CONTRIBUTING.md).

## License

[MIT](https://github.com/XandGVaz/lorawan-esp32-sx1276/blob/main/LICENSE). MCCI LMIC, installed as a dependency, has its own MIT license.
