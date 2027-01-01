// The same as basic_otaa, with ESP-IDF instead of Arduino

#include <esp_log.h>
#include <esp_timer.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";
static constexpr uint8_t UplinkFPort = 1;
static constexpr int64_t UplinkIntervalUs = 60 * 1000000LL;

// Replace with the keys of your device. Never commit real keys
static const uint8_t AppEui[8] = {0};   // least significant byte first
static const uint8_t DevEui[8] = {0};   // least significant byte first
static const uint8_t AppKey[16] = {0};  // most significant byte first

// NULL: configure() starts the SPI bus and creates the device
static spi_device_handle_t RadioSpi = NULL;
static LoRaWAN Device(&RadioSpi);

static void onDownlink(int fPort, uint8_t* data, int size) {
    ESP_LOGI(LogTag, "Downlink on fPort %d, %d bytes", fPort, size);
}

extern "C" void app_main() {
    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setFPort(UplinkFPort);
    Device.setPacketSize(sizeof(uint32_t));
    Device.setCallback(onDownlink);

    // A failed join is not retried by the library
    while (!Device.configure(DR_SF10, 14) || !Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, trying again");
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
    ESP_LOGI(LogTag, "Joined");

    int64_t lastUplink = 0;
    uint32_t counter = 0;

    while (true) {
        Device.loop();

        if (Device.isConnected() && Device.isTxReady() && esp_timer_get_time() - lastUplink >= UplinkIntervalUs) {
            lastUplink = esp_timer_get_time();
            counter++;
            Device.uplink(reinterpret_cast<const uint8_t*>(&counter));
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
