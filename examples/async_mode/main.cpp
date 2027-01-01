// async_mode: the library creates the radio and dispatch tasks; the application only queues uplinks.
#include <Arduino.h>
#include <SPI.h>
#include <esp_log.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UptimeFPort = 1;
static constexpr uint8_t HeapFPort = 2;
static constexpr uint8_t EchoFPort = 3;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

static LoRaWAN Device(&SPI, LoRaWAN::Mode::ASYNC);

// Runs in the dispatch task, outside LMIC: it may block and send uplinks
void onDownlink(int fport, uint8_t* packet, int packetSize) {
    ESP_LOGI(LogTag, "Downlink on fport %d (%d bytes)", fport, packetSize);
    Device.uplink(EchoFPort, packet, packetSize);
}

// Two tasks send uplinks: each call carries its own FPort and size
void uptimeTask(void*) {
    while (true) {
        const uint32_t uptimeMs = millis();
        if (Device.isConnected()) {
            Device.uplink(UptimeFPort, reinterpret_cast<const uint8_t*>(&uptimeMs), sizeof(uptimeMs));
        }
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}

void heapTask(void*) {
    while (true) {
        const uint32_t freeHeap = ESP.getFreeHeap();
        if (Device.isConnected()) {
            Device.uplink(HeapFPort, reinterpret_cast<const uint8_t*>(&freeHeap), sizeof(freeHeap));
        }
        vTaskDelay(pdMS_TO_TICKS(90000));
    }
}

void setup() {
    Serial.begin(115200);

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setCallback(onDownlink);

    // Creates the tasks and queues of the library
    if (!Device.configure(DR_SF10, 14, true)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        return;
    }

    // Blocks only this task while the radio task joins
    while (!Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, trying again");
        vTaskDelay(pdMS_TO_TICKS(60000));
        Device.configure(DR_SF10, 14, true);
    }

    xTaskCreate(uptimeTask, "Uptime", 3072, nullptr, 1, nullptr);
    xTaskCreate(heapTask, "Heap", 3072, nullptr, 1, nullptr);
}

// No Device.loop() here: the radio task processes the LMIC events
void loop() {
    vTaskDelete(NULL);
}
