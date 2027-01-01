// confirmed_uplink: uplinks that ask for an ACK, with the number of transmissions and the signal of the answer.
#include <Arduino.h>
#include <SPI.h>
#include <esp_log.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UplinkFPort = 1;
static constexpr unsigned long UplinkIntervalMs = 120000;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static LoRaWAN Device(&SPI);

static bool IsWaitingResult = false;

void logUplinkResult() {
    const LoRaWAN::LoRaWANState state = Device.getDeviceState();

    // 0 attempts: LMIC transmitted up to 8 times and no ACK came
    if (state.uplinkAttemptsValid && state.uplinkAttempts > 0) {
        ESP_LOGI(LogTag, "Uplink acknowledged after %u transmission(s)", state.uplinkAttempts);
    } else {
        ESP_LOGW(LogTag, "Uplink not acknowledged");
    }

    if (state.downlinkSignalValid) {
        ESP_LOGI(LogTag, "Last downlink: RSSI %d dBm, SNR %.2f dB", state.downlinkRssi, state.downlinkSnr);
    }
}

void setup() {
    Serial.begin(115200);

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setConfirmedMode(true);
    Device.setFPort(UplinkFPort);
    Device.setPacketSize(sizeof(uint32_t));

    if (!Device.configure(DR_SF10, 14)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        return;
    }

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

    if (IsWaitingResult && Device.isLastUplinkCompleted()) {
        IsWaitingResult = false;
        logUplinkResult();
    }

    if (Device.isConnected() && Device.isTxReady() && millis() - lastUplink >= UplinkIntervalMs) {
        lastUplink = millis();
        counter++;
        IsWaitingResult = Device.uplink(reinterpret_cast<const uint8_t*>(&counter));
    }

    vTaskDelay(pdMS_TO_TICKS(1));
}
