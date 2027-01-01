// freertos_tasks: one task owns the radio; the others talk to it only through queues.
#include <Arduino.h>
#include <SPI.h>
#include <esp_log.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UplinkFPort = 1;
static constexpr uint32_t MeasureIntervalMs = 60000;
static constexpr size_t MaxDownlinkSize = 64;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

struct Uplink {
    uint32_t uptimeMs;
};

struct Downlink {
    int fport;
    int size;
    uint8_t data[MaxDownlinkSize];
};

static LoRaWAN Device(&SPI);
static QueueHandle_t UplinkQueue = nullptr;
static QueueHandle_t DownlinkQueue = nullptr;

// Runs inside the LMIC event: only copies the data, never blocks
void onDownlink(int fport, uint8_t* packet, int packetSize) {
    Downlink downlink = {};

    if (packetSize > static_cast<int>(MaxDownlinkSize)) {
        ESP_LOGE(LogTag, "Downlink dropped: %d bytes", packetSize);
        return;
    }

    downlink.fport = fport;
    downlink.size = packetSize;
    memcpy(downlink.data, packet, packetSize);

    if (xQueueSend(DownlinkQueue, &downlink, 0) != pdPASS) {
        ESP_LOGE(LogTag, "Downlink dropped: queue full");
    }
}

// The only task that calls Device
void radioTask(void*) {
    Uplink uplink;

    while (!Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, trying again");
        vTaskDelay(pdMS_TO_TICKS(60000));
        Device.configure(DR_SF10, 14, true);
    }

    while (true) {
        Device.loop();

        // isTxReady() first: uplink() would wait for events that only this task processes
        if (Device.isTxReady() && xQueueReceive(UplinkQueue, &uplink, 0) == pdPASS) {
            Device.uplink(reinterpret_cast<const uint8_t*>(&uplink));
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void measureTask(void*) {
    while (true) {
        const Uplink uplink = {static_cast<uint32_t>(millis())};

        if (xQueueSend(UplinkQueue, &uplink, 0) != pdPASS) {
            ESP_LOGW(LogTag, "Uplink dropped: queue full");
        }

        vTaskDelay(pdMS_TO_TICKS(MeasureIntervalMs));
    }
}

void downlinkTask(void*) {
    Downlink downlink;

    while (true) {
        if (xQueueReceive(DownlinkQueue, &downlink, portMAX_DELAY) == pdPASS) {
            ESP_LOGI(LogTag, "Downlink on fport %d (%d bytes)", downlink.fport, downlink.size);
        }
    }
}

void setup() {
    Serial.begin(115200);

    UplinkQueue = xQueueCreate(4, sizeof(Uplink));
    DownlinkQueue = xQueueCreate(4, sizeof(Downlink));
    if (UplinkQueue == nullptr || DownlinkQueue == nullptr) {
        ESP_LOGE(LogTag, "Failed to create the queues");
        return;
    }

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setFPort(UplinkFPort);
    Device.setPacketSize(sizeof(Uplink));
    Device.setCallback(onDownlink);

    if (!Device.configure(DR_SF10, 14, true)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        return;
    }

    xTaskCreatePinnedToCore(radioTask, "Radio", 4096, nullptr, 4, nullptr, 1);
    xTaskCreatePinnedToCore(measureTask, "Measure", 2048, nullptr, 1, nullptr, 1);
    xTaskCreatePinnedToCore(downlinkTask, "Downlink", 3072, nullptr, 2, nullptr, 1);
}

void loop() {
    vTaskDelete(NULL);
}
