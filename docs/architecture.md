# Architecture

How the library works inside, in the synchronous and asynchronous modes. For the installation and the settings, see the [README](../README.md) and the [configuration](../CONFIGURATION.md).

## Layers

```text
Application        your code: sensors, payloads, decisions
    |
LoRaWAN            this library: session, clock, sub-band, sleep, modes
    |
MCCI LMIC          LoRaWAN MAC: join, RX windows, MAC commands, ADR
    |
Hardware layer     SPI, DIO interrupts and time
    |
SX1276             radio
```

The hardware layer depends on the framework, detected at compile time in `include/framework.h`. With Arduino, it is the one of LMIC. With ESP-IDF, it is `src/hal_espidf.cpp`, which uses the `spi_master`, `gpio` and `esp_timer` drivers. Everything above it is the same code, in both modes.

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

## Synchronous mode (default)

**This mode is blocking.** The library creates no tasks. Each method runs LMIC in the task that called it, protected by one **recursive mutex**.

![Synchronous mode: the tasks of the application share LMIC through a recursive mutex](images/sync-architecture.svg)

How the mutex works:

- **It blocks other tasks.** A method takes the mutex with no time limit. If another task holds it, the caller stays blocked until it is released.
- **It is recursive, so a task does not block itself.** The same task can take it again. This is needed because the methods call each other (`iniciateJoin()` calls `loop()`) and because the callback runs with the mutex already taken.
- **It is usually held for a short time**, such as one pass of `loop()`.
- **The join is the exception.** `iniciateJoin()` holds the mutex during the whole join and the clock sync uplink. Any other task that calls a method that needs LMIC waits for all that time, which can be many seconds.

Two waits do not hold the mutex, because they depend on `loop()` running in another task: `waitUplinkCompleted()` and the first part of `uplink()`. So, **in the task that calls `loop()`, check `isTxReady()` before `uplink()` or `sleepDevice()`**. Otherwise the task waits for an event that only it could process.

An uplink, step by step:

![Time diagram of an uplink in the synchronous mode: the second task waits for the mutex, and the callback runs inside loop()](images/sync-uplink.svg)

1. `uplink()` waits for the previous uplink to end and takes the mutex.
2. LMIC copies the packet, and `uplink()` returns. The transmission is not finished.
3. Your calls to `loop()` transmit and open RX1 and RX2. The network sets the delay: 1 s and 2 s by default.
4. If there is a downlink, `loop()` runs the callback.
5. `isLastUplinkCompleted()` becomes true.

Use this mode when the application has one task, or when you want to control the tasks yourself, as in the `freertos_tasks` example.

### Rules of the synchronous mode

- Call `loop()` all the time, about every 1 ms.
- Check `isTxReady()` before `uplink()` in the task that calls `loop()`.
- Do not block in the downlink callback and do not call `uplink()` in it. Copy the data: the buffer is valid only during the call.

## Asynchronous mode

The first `configure()` creates two tasks and two queues inside the `LoRaWAN` object:

![Asynchronous mode: a radio task owns LMIC, and queues connect it to the tasks of the application and to the dispatch task](images/async-architecture.svg)

- **Radio task**: the only one that runs LMIC. About every 1 ms it runs the LMIC events. It takes a command from the queue only when the previous uplink has closed its RX windows.
- **Command queue**: first in, first out. `uplink()` and `sleepDevice()` copy their data to it and return. If it is full, `uplink()` waits at most `LORAWAN_ASYNC_COMMAND_TIMEOUT_MS` and then returns `false`. The other methods wait for a free place, because losing a sleep or a join would go unnoticed.
- **Commands with an answer**: `configure()` and `iniciateJoin()` also go through the queue, but the caller waits for the result. Only that task waits.
- **Published values**: after each pass, the radio task publishes the connection, the radio availability and the device state. The other tasks read these copies, so they never wait for LMIC, not even during a join.
- **Dispatch task**: runs the callback with its own copy of the downlink. A slow callback does not delay the RX windows. If the downlink queue fills up, new downlinks are dropped with an error in the log.

An uplink, step by step:

![Time diagram of an uplink in the asynchronous mode: the task only copies the packet to the queue, and the callback runs in the dispatch task](images/async-uplink.svg)

1. `uplink()` checks the FPort and the size, copies the packet to the queue and returns `true`. **This means queued, not transmitted.** If the device is not joined when its turn comes, the uplink is dropped with an error in the log.
2. When the radio is free, the radio task takes the packet and gives it to LMIC.
3. The radio task transmits, opens RX1 and RX2 and processes the events.
4. If there is a downlink, its copy goes to the downlink queue, and the dispatch task runs the callback.
5. With no other command waiting, `isLastUplinkCompleted()` and `isTxReady()` become true.

`sleepDevice()` asks for the sleep and returns. The radio task sleeps when the queue is empty, the radio is free and the callbacks ended. So an uplink sent by a callback still goes out before the sleep. A callback that takes more than `LORAWAN_ASYNC_DISPATCH_TIMEOUT_MS` is interrupted. Tasks that keep sending uplinks delay the sleep: stop them before calling `sleepDevice()`.

The recursive mutex still exists in this mode, but the radio task is the only one that uses it, so your tasks do not wait for it. Four methods are exceptions: `saveStates()`, `restoreStates()`, `lockRadioPinsForSleep()` and `unlockRadioPinsAfterSleep()`. They do not go through the queue, and the library already calls them when needed: do not call them in this mode.

Use this mode when several tasks send uplinks, when a task cannot stop during the join, or when the callback needs time.

### Rules of the asynchronous mode

- Do not call `loop()`: it does nothing outside the radio task.
- Call `configure()` and `iniciateJoin()` before the first `uplink()`.
- Do not give your tasks a higher priority than the radio task on the same core if they use the CPU for a long time.
