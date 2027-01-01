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
- Two modes, chosen in the constructor: synchronous (default, blocking) and asynchronous (the library creates its own tasks and queues)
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

**Never commit real keys.**

## Architecture

### Layers

```text
Application        your code: sensors, payloads, decisions
    |
LoRaWAN            this library: session, clock, sub-band, sleep, modes
    |
MCCI LMIC          LoRaWAN MAC: join, RX windows, MAC commands, ADR
    |
LMIC HAL + SPI     registers and DIO interrupts
    |
SX1276             radio
```

LMIC has two limits that explain both modes:

- **It is cooperative.** Nothing happens by itself: transmissions, RX windows and events only move forward when `loop()` runs. A late `loop()` loses downlinks.
- **It is not thread-safe.** Two tasks cannot be inside it at the same time.

The modes differ in **who runs LMIC** and in **how the other tasks are kept out of it**:

| | `Mode::SYNC` (default) | `Mode::ASYNC` |
| --- | --- | --- |
| Who runs LMIC | The task that calls the method | Only the radio task of the library |
| Who calls `loop()` | Your application | The radio task |
| Protection of LMIC | Recursive mutex | A single owner task, and queues |
| `uplink()` | Waits for the previous uplink, then gives the packet to LMIC | Copies the packet to a queue and returns |
| `iniciateJoin()` | Blocks the caller **and every task that calls the library** | Blocks only the caller |
| State queries, such as `isConnected()` | Wait for the mutex | Read the last published value, without waiting for LMIC |
| Downlink callback | Inside the LMIC event: must not block | In the dispatch task: may block |
| `sleepDevice()` | Sleeps before returning | Queues the request and returns |
| Extra memory | None | Two task stacks and two queues |

```cpp
static LoRaWAN Device(&SPI);                         // synchronous
static LoRaWAN Device(&SPI, LoRaWAN::Mode::ASYNC);   // asynchronous
```

### Synchronous mode (default)

**This mode is blocking.** The library creates no tasks. Each method runs LMIC in the task that called it, protected by one **recursive mutex**.

```text
Task A: loop() ------+
                     +--> recursive mutex --> LMIC --> SX1276
Task B: uplink() ----+                          |
  (waits while A holds the mutex)               v
                                        downlink callback
                                        (in the task that runs loop())
```

How the mutex works:

- **It blocks other tasks.** A method takes the mutex with no time limit. If another task holds it, the caller stays blocked until it is released.
- **It is recursive, so a task does not block itself.** The same task can take it again. This is needed because the methods call each other (`iniciateJoin()` calls `loop()`) and because the callback runs with the mutex already taken.
- **It is usually held for a short time**, such as one pass of `loop()`.
- **The join is the exception.** `iniciateJoin()` holds the mutex during the whole join and the clock sync uplink. Any other task that calls a method that needs LMIC waits for all that time, which can be many seconds.

Two waits do not hold the mutex, because they depend on `loop()` running in another task: `waitUplinkCompleted()` and the first part of `uplink()`. So, **in the task that calls `loop()`, check `isTxReady()` before `uplink()` or `sleepDevice()`**. Otherwise the task waits for an event that only it could process.

An uplink, step by step:

1. `uplink()` waits for the previous uplink to end and takes the mutex.
2. LMIC copies the packet, and `uplink()` returns. The transmission is not finished.
3. Your calls to `loop()` transmit and open RX1 and RX2. The network sets the delay: 1 s and 2 s by default.
4. If there is a downlink, `loop()` runs the callback.
5. `isLastUplinkCompleted()` becomes true.

Use this mode when the application has one task, or when you want to control the tasks yourself, as in the `freertos_tasks` example.

### Asynchronous mode

The first `configure()` creates two tasks and two queues inside the `LoRaWAN` object:

```text
Your tasks                     Radio task (only owner of LMIC)
----------                     -------------------------------
configure()    --+
iniciateJoin() --+-- command --> runs one command when the
uplink()       --+   queue      radio is free, and runs loop()
sleepDevice()  --+                  |              |
                                    |              +--> LMIC --> SX1276
isConnected()    <-- published -----+
isTxReady()          values         |
getDeviceState()                    | downlink queue
                                    v
                               Dispatch task
                               -------------
                               runs the downlink callback
```

- **Radio task**: the only one that runs LMIC. About every 1 ms it runs the LMIC events. It takes a command from the queue only when the previous uplink has closed its RX windows.
- **Command queue**: first in, first out. `uplink()` and `sleepDevice()` copy their data to it and return. If it is full, `uplink()` waits at most `LORAWAN_ASYNC_COMMAND_TIMEOUT_MS` and then returns `false`. The other methods wait for a free place, because losing a sleep or a join would go unnoticed.
- **Commands with an answer**: `configure()` and `iniciateJoin()` also go through the queue, but the caller waits for the result. Only that task waits.
- **Published values**: after each pass, the radio task publishes the connection, the radio availability and the device state. The other tasks read these copies, so they never wait for LMIC, not even during a join.
- **Dispatch task**: runs the callback with its own copy of the downlink. A slow callback does not delay the RX windows. If the downlink queue fills up, new downlinks are dropped with an error in the log.

An uplink, step by step:

1. `uplink()` checks the FPort and the size, copies the packet to the queue and returns `true`. **This means queued, not transmitted.** If the device is not joined when its turn comes, the uplink is dropped with an error in the log.
2. When the radio is free, the radio task takes the packet and gives it to LMIC.
3. The radio task transmits, opens RX1 and RX2 and processes the events.
4. If there is a downlink, its copy goes to the downlink queue, and the dispatch task runs the callback.
5. With no other command waiting, `isLastUplinkCompleted()` and `isTxReady()` become true.

`sleepDevice()` asks for the sleep and returns. The radio task sleeps when the queue is empty, the radio is free and the callbacks ended. So an uplink sent by a callback still goes out before the sleep. A callback that takes more than `LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS` is interrupted. Tasks that keep sending uplinks delay the sleep: stop them before calling `sleepDevice()`.

The recursive mutex still exists in this mode, but the radio task is the only one that uses it, so your tasks do not wait for it. Four methods are exceptions: `saveStates()`, `restoreStates()`, `lockRadioPinsForSleep()` and `unlockRadioPinsAfterSleep()`. They do not go through the queue, and the library already calls them when needed: do not call them in this mode.

Use this mode when several tasks send uplinks, when a task cannot stop during the join, or when the callback needs time.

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
