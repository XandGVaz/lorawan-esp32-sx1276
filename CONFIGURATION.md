# Configuration

All the settings of the library: the ones fixed when you build, and the ones you can change while the device runs. For the installation, see the [README](README.md).

## Compile time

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

## SPI handler

The library detects the framework at compile time, and the constructor takes the SPI handler of that framework:

| Framework | SPI handler | Example |
| --- | --- | --- |
| Arduino | `SPIClass*` | `static LoRaWAN Device(&SPI);` |
| ESP-IDF | `spi_device_handle_t*` | `static spi_device_handle_t RadioSpi = NULL;`<br>`static LoRaWAN Device(&RadioSpi);` |

In ESP-IDF, if the handle is `NULL`, `configure()` starts the SPI bus and creates the device. If your application already created the device, the library uses it: it needs SPI mode 0, `LORA_SS` as the chip select and a bus with DMA.

All the other methods are the same in both frameworks.

## Run time

Call these methods from your code. No new build is needed if the values come from a downlink, from flash or from any other source.

| Setting | Method | Default | When it takes effect |
| --- | --- | --- | --- |
| Synchronous or asynchronous mode | Constructor | `Mode::SYNC` | For the life of the object |
| AppEUI, DevEUI, AppKey | `setKeys()` | None, required. EUIs: least significant byte first; AppKey: most significant byte first | Next join |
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
