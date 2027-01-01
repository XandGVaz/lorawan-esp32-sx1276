// runtime_settings: sub-band, spreading factor, power and ADR changed by a downlink, without flashing the device again.
#include <Arduino.h>
#include <SPI.h>
#include <esp_log.h>
#include "LoRaWAN.h"

static constexpr const char* LogTag = "Example";

static constexpr uint8_t UplinkFPort = 1;
static constexpr uint8_t SettingsFPort = 10;
static constexpr unsigned long SleepDurationMs = 60 * 1000;

// Replace with the values of your device in the network server. EUIs: least significant byte first; AppKey: most significant byte first
static const uint8_t AppEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t DevEui[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
static const uint8_t AppKey[16] = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

struct RadioSettings {
    uint8_t subBand;
    uint8_t spreadingFactor;
    uint8_t txPower;
    bool adr;
};

// Kept in deep sleep; a power-on goes back to these values
static RTC_DATA_ATTR RadioSettings Settings = {LoRaWAN::DEFAULT_SUB_BAND, 10, 14, true};

static LoRaWAN Device(&SPI);

// Downlink on SettingsFPort: sub-band (1-8), spreading factor (7-12), power in dBm (2-20), ADR (0 or 1)
void onDownlink(int fport, uint8_t* packet, int packetSize) {
    if (fport != SettingsFPort || packetSize != 4) {
        ESP_LOGW(LogTag, "Downlink ignored: fport=%d size=%d", fport, packetSize);
        return;
    }

    const bool isValid =
        packet[0] >= 1 && packet[0] <= LoRaWAN::SUB_BAND_COUNT &&
        packet[1] >= 7 && packet[1] <= 12 &&
        packet[2] >= 2 && packet[2] <= 20 &&
        packet[3] <= 1;

    if (isValid) {
        Settings = {packet[0], packet[1], packet[2], packet[3] == 1};
        ESP_LOGI(LogTag, "New settings, used after the next wake up");
    } else {
        ESP_LOGW(LogTag, "Settings out of range, keeping the current ones");
    }
}

void setup() {
    Serial.begin(115200);

    Device.setKeys(AppEui, DevEui, AppKey);
    Device.setFPort(UplinkFPort);
    Device.setPacketSize(sizeof(Settings));
    Device.setCallback(onDownlink);
    Device.setSubBand(Settings.subBand);

    // configure() takes the data rate: DR0 = SF12 ... DR5 = SF7
    const uint8_t dataRate = DR_SF12 + (12 - Settings.spreadingFactor);

    // Last argument 0: asks for the network time in every wake up
    if (!Device.configure(dataRate, Settings.txPower, Settings.adr, false, 0)) {
        ESP_LOGE(LogTag, "Failed to configure the LoRaWAN device");
        Device.sleepDevice(SleepDurationMs);
    }

    if (!Device.iniciateJoin()) {
        ESP_LOGW(LogTag, "Join failed, retrying after the sleep");
        Device.sleepDevice(SleepDurationMs);
    }

    // Reports the settings in use
    const RadioSettings current = Settings;
    Device.uplink(reinterpret_cast<const uint8_t*>(&current));

    while (!Device.isTxReady()) {
        Device.loop();
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    Device.sleepDevice(SleepDurationMs);
}

void loop() {
}
