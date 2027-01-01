#include "hal_espidf.h"

#if LORAWAN_FRAMEWORK_ESPIDF

#include <atomic>
#include <cstring>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lmic.h>
#include <hal/hal.h>
#include "../include/config.h"

// Hardware layer of LMIC for ESP-IDF: it replaces src/hal/hal.cpp of LMIC, which needs Arduino

static constexpr const char* LogTag = "LoRaWAN_HAL";

/*=========================================== SPI =======================================================*/
// Register address (1) and the whole FIFO of the SX1276 (255), rounded up to the 4 bytes of the DMA
static constexpr size_t SpiBufferSize = 260;

// Only one task runs LMIC at a time, so the buffers are never shared
WORD_ALIGNED_ATTR static DMA_ATTR uint8_t SpiTxBuffer[SpiBufferSize];
WORD_ALIGNED_ATTR static DMA_ATTR uint8_t SpiRxBuffer[SpiBufferSize];

static spi_device_handle_t RadioSpi = nullptr;

bool beginRadioSpi(spi_device_handle_t* handler, int miso, int mosi, int sck) {
    if (handler == nullptr) {
        ESP_LOGE(LogTag, "SPI not started: the constructor received a null pointer");
        return false;
    }

    // Created by the application, or by a previous configure()
    if (*handler != nullptr) {
        RadioSpi = *handler;
        return true;
    }

    spi_bus_config_t bus = {};
    bus.miso_io_num = miso;
    bus.mosi_io_num = mosi;
    bus.sclk_io_num = sck;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = SpiBufferSize;

    // ESP_ERR_INVALID_STATE: the application already started this bus, for another device
    esp_err_t error = spi_bus_initialize(LORAWAN_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (error != ESP_OK && error != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(LogTag, "Failed to start the SPI bus: %s", esp_err_to_name(error));
        return false;
    }

    spi_device_interface_config_t device = {};
    device.mode = 0;
    device.clock_speed_hz = static_cast<int>(LMIC_SPI_FREQ);
    device.spics_io_num = LORA_SS;
    device.queue_size = 1;

    error = spi_bus_add_device(LORAWAN_SPI_HOST, &device, handler);
    if (error != ESP_OK) {
        *handler = nullptr;
        ESP_LOGE(LogTag, "Failed to add the radio to the SPI bus: %s", esp_err_to_name(error));
        return false;
    }

    RadioSpi = *handler;
    ESP_LOGD(LogTag, "SPI ready: MISO=%d MOSI=%d SCK=%d SS=%d", miso, mosi, sck, LORA_SS);
    return true;
}

static void transferSpi(u1_t command, const u1_t* txData, u1_t* rxData, size_t size) {
    if (size + 1 > SpiBufferSize) {
        ESP_LOGE(LogTag, "SPI transfer dropped: %u bytes", static_cast<unsigned>(size));
        return;
    }

    SpiTxBuffer[0] = command;
    if (txData != nullptr) {
        memcpy(&SpiTxBuffer[1], txData, size);
    } else {
        memset(&SpiTxBuffer[1], 0, size);
    }

    spi_transaction_t transaction = {};
    transaction.length = (size + 1) * 8;
    transaction.tx_buffer = SpiTxBuffer;
    transaction.rx_buffer = SpiRxBuffer;

    const esp_err_t error = spi_device_polling_transmit(RadioSpi, &transaction);
    if (error != ESP_OK) {
        // Zeros instead of the bytes of the previous transfer
        memset(SpiRxBuffer, 0, sizeof(SpiRxBuffer));
        ESP_LOGE(LogTag, "SPI transfer failed: %s", esp_err_to_name(error));
    }

    if (rxData != nullptr) {
        memcpy(rxData, &SpiRxBuffer[1], size);
    }
}

void lmic_hal_spi_write(u1_t cmd, const u1_t* buf, size_t len) {
    transferSpi(cmd, buf, nullptr, len);
}

void lmic_hal_spi_read(u1_t cmd, u1_t* buf, size_t len) {
    transferSpi(cmd, nullptr, buf, len);
}

// Only the SX126x has a BUSY pin
bit_t lmic_hal_radio_spi_is_busy() {
    return 0;
}

/*=========================================== DIO interrupts ============================================*/
// Time of the first edge of each DIO not processed yet, 0 when there is none
static std::atomic<ostime_t> DioTime[NUM_DIO];

static void saveDioTime(int dio) {
    const ostime_t now = os_getTime();
    ostime_t none = 0;
    DioTime[dio].compare_exchange_strong(none, now != 0 ? now : 1);
}

#if defined(LMIC_USE_INTERRUPTS)
// Only saves the time: LMIC reads the radio later, in the task that runs it
static void onDioInterrupt(void* argument) {
    saveDioTime(static_cast<int>(reinterpret_cast<intptr_t>(argument)));
}
#else
void lmic_hal_pollPendingIRQs_helper() {
    static bool isHigh[NUM_DIO] = {};

    for (int dio = 0; dio < NUM_DIO; dio++) {
        if (lmic_pins.dio[dio] == LMIC_UNUSED_PIN) {
            continue;
        }

        const bool isHighNow = gpio_get_level(static_cast<gpio_num_t>(lmic_pins.dio[dio])) != 0;
        if (isHighNow && !isHigh[dio]) {
            saveDioTime(dio);
        }
        isHigh[dio] = isHighNow;
    }
}
#endif

static bool beginDioPins() {
#if defined(LMIC_USE_INTERRUPTS)
    // ESP_ERR_INVALID_STATE: the application already installed the service
    const esp_err_t serviceError = gpio_install_isr_service(0);
    if (serviceError != ESP_OK && serviceError != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(LogTag, "Failed to install the GPIO interrupt service: %s", esp_err_to_name(serviceError));
        return false;
    }
#endif

    for (int dio = 0; dio < NUM_DIO; dio++) {
        if (lmic_pins.dio[dio] == LMIC_UNUSED_PIN) {
            continue;
        }

        const gpio_num_t pin = static_cast<gpio_num_t>(lmic_pins.dio[dio]);
        gpio_config_t config = {};
        config.pin_bit_mask = 1ULL << pin;
        config.mode = GPIO_MODE_INPUT;
#if defined(LMIC_USE_INTERRUPTS)
        config.intr_type = GPIO_INTR_POSEDGE;
#endif

        esp_err_t error = gpio_config(&config);
#if defined(LMIC_USE_INTERRUPTS)
        if (error == ESP_OK) {
            error = gpio_isr_handler_add(pin, onDioInterrupt, reinterpret_cast<void*>(static_cast<intptr_t>(dio)));
        }
#endif
        if (error != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to configure DIO%d on pin %d: %s", dio, static_cast<int>(pin), esp_err_to_name(error));
            return false;
        }
    }

    return true;
}

void lmic_hal_processPendingIRQs() {
    for (int dio = 0; dio < NUM_DIO; dio++) {
        const ostime_t time = DioTime[dio].exchange(0);
        if (time != 0) {
            radio_irq_handler_v2(dio, time);
        }
    }
}

// The interrupts only save a time, so LMIC does not need to turn them off: it only counts the calls
static uint8_t IrqLevel = 0;

void lmic_hal_disableIRQs() {
    IrqLevel++;
}

void lmic_hal_enableIRQs() {
    IrqLevel--;

#if !defined(LMIC_USE_INTERRUPTS)
    if (IrqLevel == 0) {
        lmic_hal_pollPendingIRQs_helper();
    }
#endif
}

uint8_t lmic_hal_getIrqLevel() {
    return IrqLevel;
}

/*=========================================== Radio pins ================================================*/
void lmic_hal_pin_rst(u1_t val) {
    if (lmic_pins.rst == LMIC_UNUSED_PIN) {
        return;
    }

    const gpio_num_t pin = static_cast<gpio_num_t>(lmic_pins.rst);

    // 0 and 1 drive the pin, any other value leaves it floating
    if (val == 0 || val == 1) {
        gpio_set_level(pin, val);
        gpio_set_direction(pin, GPIO_MODE_OUTPUT);
    } else {
        gpio_set_direction(pin, GPIO_MODE_INPUT);
    }
}

// The boards with SX1276 switch the antenna in the radio itself
void lmic_hal_pin_rxtx(u1_t) {}

/*=========================================== Time ======================================================*/
// Spin instead of sleeping below this, so the RX windows open on time
static constexpr int WaitSpinMs = 9;
static constexpr int WaitStepMs = 8;

u4_t lmic_hal_ticks() {
    return static_cast<u4_t>(esp_timer_get_time() >> US_PER_OSTICK_EXPONENT);
}

// Negative when the time has passed
static s4_t ticksUntil(u4_t time) {
    return static_cast<s4_t>(time - lmic_hal_ticks());
}

u4_t lmic_hal_waitUntil(u4_t time) {
    const s4_t delta = ticksUntil(time);
    if (delta < 0) {
        return -delta;
    }

    while (ticksUntil(time) > ms2osticks(WaitSpinMs)) {
        vTaskDelay(pdMS_TO_TICKS(WaitStepMs));
    }

    while (ticksUntil(time) > 0) {
        esp_rom_delay_us(US_PER_OSTICK);
    }

    return 0;
}

u1_t lmic_hal_checkTimer(u4_t targettime) {
    return ticksUntil(targettime) <= 0;
}

void lmic_hal_sleep() {}

/*=========================================== Start and failure =========================================*/
static lmic_hal_failure_handler_t* FailureHandler = nullptr;

void lmic_hal_set_failure_handler(lmic_hal_failure_handler_t* handler) {
    FailureHandler = handler;
}

void lmic_hal_failed(const char* file, u2_t line) {
    if (FailureHandler != nullptr) {
        FailureHandler(file, line);
    }

    // LMIC cannot continue after a failed assert
    ESP_LOGE(LogTag, "LMIC assert failed at %s:%u", file, static_cast<unsigned>(line));
    abort();
}

void lmic_hal_init_ex(const void*) {
    if (RadioSpi == nullptr || !beginDioPins()) {
        lmic_hal_failed(__FILE__, __LINE__);
    }

    // Floating until LMIC resets the radio
    lmic_hal_pin_rst(2);
}

void lmic_hal_init() {
    lmic_hal_init_ex(&lmic_pins);
}

/*=========================================== Board options =============================================*/
// Same values as the default board of LMIC
s1_t lmic_hal_getRssiCal() {
    return lmic_pins.rssi_cal;
}

ostime_t lmic_hal_setModuleActive(bit_t) {
    return 0;
}

bit_t lmic_hal_queryUsingTcxo() {
    return 0;
}

bit_t lmic_hal_queryUsingDcdc() {
    return 0;
}

bit_t lmic_hal_queryUsingDIO2AsRfSwitch() {
    return 0;
}

bit_t lmic_hal_queryUsingDIO3AsTCXOSwitch() {
    return 0;
}

uint8_t lmic_hal_getTxPowerPolicy(u1_t, s1_t, u4_t) {
    return LMICHAL_radio_tx_power_policy_paboost;
}

#endif
