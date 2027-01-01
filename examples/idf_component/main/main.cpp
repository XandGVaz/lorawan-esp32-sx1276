// idf_component: native ESP-IDF project (idf.py), in the asynchronous mode. The library runs the radio in its own task

#include <esp_log.h>
#include <esp_timer.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";
static constexpr uint8_t UplinkFPort = 1;
static constexpr uint32_t UplinkIntervalMs = 60000;

// Replace with the keys of your device. Never commit real keys
static const uint8_t AppEui[8] = {0};   // least significant byte first
static const uint8_t DevEui[8] = {0};   // least significant byte first
static const uint8_t AppKey[16] = {0};  // most significant byte first

// NULL: configure() starts the SPI bus and creates the device, with the pins of menuconfig
static spi_device_handle_t RadioSpi = NULL;
static LoRaWAN Device(&RadioSpi, LoRaWAN::Mode::ASYNC);

static void onDownlink(int fPort, uint8_t* data, int size) {
    ESP_LOGI(LogTag, "Downlink on fPort %d, %d bytes", fPort, size);
}

extern "C" void app_main() {
    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setCallback(onDownlink);

    // A failed join is not retried by the library
    while (!Device.configure(DR_SF10, 14) || !Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, trying again");
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
    ESP_LOGI(LogTag, "Joined");

    while (true) {
        const uint32_t uptimeSec = static_cast<uint32_t>(esp_timer_get_time() / 1000000);

        // Only queued: the radio task sends it
        if (!Device.uplink(UplinkFPort, reinterpret_cast<const uint8_t*>(&uptimeSec), sizeof(uptimeSec))) {
            ESP_LOGW(LogTag, "Uplink not queued");
        }

        vTaskDelay(pdMS_TO_TICKS(UplinkIntervalMs));
    }
}
