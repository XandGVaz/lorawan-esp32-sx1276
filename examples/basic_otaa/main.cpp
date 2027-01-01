// basic_otaa: OTAA join and one unconfirmed uplink per minute, with the downlinks printed.
#include <Arduino.h>
#include <SPI.h>
#include "LoRaWAN.h"
#include <esp_log.h>

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UplinkFPort = 1;
static constexpr unsigned long UplinkIntervalMs = 60000;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static LoRaWAN Device(&SPI);

void onDownlink(int fport, uint8_t* packet, int packetSize) {
    ESP_LOGI(LogTag, "Downlink on fport %d (%d bytes)", fport, packetSize);
    ESP_LOG_BUFFER_HEX(LogTag, packet, packetSize);
}

void setup() {
    Serial.begin(115200);

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setConfirmedMode(false);
    Device.setFPort(UplinkFPort);

    Device.setPacketSize(sizeof(uint32_t));

    if (!Device.configure(DR_SF7, 14, false, false)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        return;
    }

    Device.setCallback(onDownlink);

    // A failed join is not retried by the library
    while (!Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, trying again");
        delay(60000);
    }
    ESP_LOGI(LogTag, "Joined");
}

void loop() {
    static unsigned long lastUplink = 0;
    static uint32_t counter = 0;

    Device.loop();

    if (Device.isConnected() && Device.isTxReady() && millis() - lastUplink >= UplinkIntervalMs) {
        lastUplink = millis();

        counter++;
        Device.uplink(reinterpret_cast<const uint8_t*>(&counter));

        LoRaWAN::LoRaWANState state = Device.getDeviceState();
        ESP_LOGI(LogTag, "Uplink %lu queued (seqnoUp=%lu, acks=%lu)",
                 (unsigned long)counter, (unsigned long)state.sequencialNumberUp,
                 (unsigned long)state.sequencialNumberAck);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
}
