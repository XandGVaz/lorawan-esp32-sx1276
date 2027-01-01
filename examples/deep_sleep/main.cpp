// deep_sleep: one uplink per boot and deep sleep in between; the session survives in RTC memory, so only the first boot joins.
#include <Arduino.h>
#include <SPI.h>
#include "LoRaWAN.h"
#include <esp_log.h>

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UplinkFPort = 1;
static constexpr unsigned long SleepDurationMs = 10 * 60 * 1000;
static constexpr unsigned long JoinRetrySleepMs = 5 * 60 * 1000;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static RTC_DATA_ATTR uint32_t BootCount = 0;

static LoRaWAN Device(&SPI);

void onDownlink(int fport, uint8_t* packet, int packetSize) {
    ESP_LOGI(LogTag, "Downlink on fport %d (%d bytes)", fport, packetSize);
}

void setup() {
    Serial.begin(115200);
    BootCount++;

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setFPort(UplinkFPort);
    Device.setPacketSize(sizeof(BootCount));

    if (!Device.configure(DR_SF7, 14, false, false)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        Device.sleepDevice(JoinRetrySleepMs);
    }

    Device.setCallback(onDownlink);

    if (!Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, retrying after the sleep");
        Device.sleepDevice(JoinRetrySleepMs);
    }

    Device.uplink(reinterpret_cast<const uint8_t*>(&BootCount));
    ESP_LOGI(LogTag, "Boot %lu: uplink queued", (unsigned long)BootCount);

    while (!Device.isTxReady()) {
        Device.loop();
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    ESP_LOGI(LogTag, "Sleeping for %lu ms", SleepDurationMs);
    Device.sleepDevice(SleepDurationMs);
}

void loop() {
}
