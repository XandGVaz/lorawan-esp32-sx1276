#include "../include/LoRaWAN.h"
#include <lmic/hal.h>
#include <lmic/lmic_bandplan.h>
#include <esp_log.h>
#include <sys/time.h>
#include <ctime>

static constexpr const char* LogTag = "LoRaWAN";

/*=========================================== Radio register constants ==================================*/
static constexpr u1_t RadioRegOpMode = 0x01;
static constexpr u1_t RadioSpiWriteMask = 0x80;
static constexpr u1_t RadioOpModeMask = 0x07;
static constexpr u1_t RadioOpModeStandby = 0x01;

/*=========================================== Signal range ==============================================*/
// Plausible range of the signal; a reading out of it is discarded
static constexpr int SignalRssiMinDbm = -200;
static constexpr int SignalRssiMaxDbm = 0;
static constexpr float SignalSnrMinDb = -40.0f;
static constexpr float SignalSnrMaxDb = 40.0f;

static bool isSignalInRange(int rssiDbm, float snrDb) {
    return rssiDbm >= SignalRssiMinDbm && rssiDbm <= SignalRssiMaxDbm &&
        snrDb >= SignalSnrMinDb && snrDb <= SignalSnrMaxDb;
}

/*=========================================== Dwell time ================================================*/
// MaxEIRP index of the TxParamSetupReq table for 30 dBm, the AU915 default
static constexpr uint8_t TxParamMaxEirp30Dbm = 13;

// MCCI LMIC 5.0.1 swaps the AU915 frame length tables, so the uplink dwell bit is written inverted
static void applyDwellTime() {
#if LORAWAN_DWELL_TIME
    LMIC.txParam = TxParamMaxEirp30Dbm << MCMD_TxParam_MaxEIRP_SHIFT;
#else
    LMIC.txParam = (TxParamMaxEirp30Dbm << MCMD_TxParam_MaxEIRP_SHIFT) | MCMD_TxParam_TxDWELL_MASK;
#endif
}

/*=========================================== Scheduled poll ============================================*/
// FPort (1) and MIC (4) of a frame with payload
static constexpr size_t FramePortAndMicSize = 5;

// MAC answers LMIC adds besides pendMacData: RXParamSetupAns (2), RXTimingSetupAns (1) and DeviceTimeReq (1)
static constexpr size_t ExtraMacAnswersMaxSize = 4;

/*=========================================== Clock sync constants ======================================*/
static constexpr int64_t GpsToUnixEpochOffsetSec = 315964800;  // Seconds from 1970-01-01 (Unix) to 1980-01-06 (GPS epoch)
static constexpr int64_t GpsUtcLeapSeconds = 18;               // GPS time is ahead of UTC by this many leap seconds (since 2017)
static constexpr time_t ClockSyncedMinEpoch = 1704067200;      // 2024-01-01 UTC, anything older means the clock was never set

/*=========================================== LoRaWAN global variables ==================================*/
// Session keys, Netid and Devaddr, kept in RTC memory after deep sleep reset
static RTC_DATA_ATTR LoRaWAN::SessionKeys RtcSessionKeys = {};

// LMIC states saved in RTC memory
static RTC_DATA_ATTR LoRaWAN::LoRaWANState RtcState = {};

// Keys and EUIs, global because LMIC reads them through os_getArtEui, os_getDevEui and os_getDevKey
static RTC_DATA_ATTR LoRaWAN::OtaaKeys RtcOtaaKeys = {};

// Unix epoch of the last successful clock sync, 0 until the first one
static RTC_DATA_ATTR time_t RtcLastClockSync = 0;

/*=========================================== LMIC Library functions ======================================*/
// Define keys and EUIs
void os_getArtEui(u1_t* buf) {memcpy_P(buf, RtcOtaaKeys.appEui, 8);}
void os_getDevEui(u1_t* buf) {memcpy_P(buf, RtcOtaaKeys.devEui, 8);}
void os_getDevKey(u1_t* buf) {memcpy_P(buf, RtcOtaaKeys.appKey, 16);}

// LoRaWAN pin mapping of the Heltec WiFi LoRa 32 V2 (const in LMIC: change the values and recompile)
const lmic_pinmap lmic_pins = {
    .nss = LORA_SS,
    .rxtx = LMIC_UNUSED_PIN,
    .rst = LORA_RST,
    .dio = {LORA_DIO0, LORA_DIO1, LORA_DIO2},
};

void LoRaWAN::finishConfirmedUplink() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    _isConfirmedUplinkPending = false;

    if (_confirmedUplinkAttempts > 0) {
        const bool acknowledged = (LMIC.txrxFlags & TXRX_ACK) != 0;
        RtcState.uplinkAttempts = acknowledged ? _confirmedUplinkAttempts : 0;
        RtcState.uplinkAttemptsValid = true;
        ESP_LOGD(LogTag, "Confirmed uplink finished: ack=%d transmissions=%u", acknowledged, _confirmedUplinkAttempts);
    } else {
        ESP_LOGW(LogTag, "Confirmed uplink finished without any transmission");
    }

    // LMIC lowers the data rate in the retries: without ADR, nothing would bring the configured one back
    if (!_adrMode) {
        LMIC_setDrTxpow(_dataRate, _txPower);
    }

    xSemaphoreGiveRecursive(_lmicMutex);
}

void LoRaWAN::updateDownlinkSignal() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // LMIC keeps the RSSI with a +RSSI_OFF bias and the SNR in 1/SNR_SCALEUP dB
    const int rssi = static_cast<int>(LMIC.rssi) - RSSI_OFF;
    const float snr = LMIC.snr / static_cast<float>(SNR_SCALEUP);

    if (isSignalInRange(rssi, snr)) {
        RtcState.downlinkRssi = rssi;
        RtcState.downlinkSnr = snr;
        RtcState.downlinkSignalValid = true;
        ESP_LOGD(LogTag, "Downlink signal: RSSI %d dBm, SNR %.2f dB", rssi, snr);
    } else {
        RtcState.downlinkSignalValid = false;
        ESP_LOGW(LogTag, "Downlink signal out of range, discarded: RSSI %d dBm, SNR %.2f dB", rssi, snr);
    }

    xSemaphoreGiveRecursive(_lmicMutex);
}

// LoRaWAN event handler, registered in LMIC by configure()
void LoRaWAN::onLmicEvent(void* userData, ev_t ev) {
    LoRaWAN* instance = static_cast<LoRaWAN*>(userData);

    xSemaphoreTakeRecursive(instance->_lmicMutex, portMAX_DELAY);

    switch(ev) {
        case EV_SCAN_TIMEOUT:
            ESP_LOGW(LogTag, "EV_SCAN_TIMEOUT");
            break;

        case EV_BEACON_FOUND:
            ESP_LOGD(LogTag, "EV_BEACON_FOUND");
            break;

        case EV_BEACON_MISSED:
            ESP_LOGW(LogTag, "EV_BEACON_MISSED");
            break;

        case EV_BEACON_TRACKED:
            ESP_LOGD(LogTag, "EV_BEACON_TRACKED");
            break;

        case EV_JOINING:
            ESP_LOGD(LogTag, "EV_JOINING");
            break;

        case EV_JOINED:
            // Set joined flag to true and disable link check validation (automatically enabled during join, but not needed in this application)
            RtcState.isJoined = true;
            ESP_LOGD(LogTag, "EV_JOINED");

            // Disable link check validation (automatically enabled during join, but not needed in this application)
            LMIC_setLinkCheckMode(0);

            // Starting the join resets the TX params to the AU915 default (dwell time on)
            applyDwellTime();

            // The join runs at the LMIC join data rate (DR2 in AU915): back to the data rate of configure()
            LMIC_setDrTxpow(instance->_dataRate, instance->_txPower);

            // Save session keys, Netid and Devaddr in RTC memory to restore after deep sleep reset
            LMIC_getSessionKeys(&RtcSessionKeys.netId, &RtcSessionKeys.devAddr, RtcSessionKeys.nwkKey, RtcSessionKeys.artKey);

            // A configure() before the first sleep restores the states of this session
            instance->saveStates();

            // The event only comes with a valid join accept, the frame of the last RSSI and SNR
            instance->updateDownlinkSignal();
            break;

        case EV_JOIN_FAILED:
            // Set join failed flag to stop waiting in iniciateJoin
            instance->_isJoinFailed = true;
            ESP_LOGE(LogTag, "EV_JOIN_FAILED");
            break;

        case EV_REJOIN_FAILED:
            ESP_LOGE(LogTag, "EV_REJOIN_FAILED");
            break;

        case EV_TXCOMPLETE:
            // Increment uplink sequence number and log event
            RtcState.sequencialNumberUp = LMIC.seqnoUp;

            ESP_LOGD(LogTag, "EV_TXCOMPLETE (includes waiting for RX windows)");

            // Check for ack and received data
            if (LMIC.txrxFlags & TXRX_ACK) {
                // Increment ack packets counter in RTC memory
                ESP_LOGD(LogTag, "EV_RECEIVED_ACK");
                RtcState.sequencialNumberAck++;
            }

            if (instance->_isConfirmedUplinkPending) {
                instance->finishConfirmedUplink();
            }

            // DNW1/DNW2 only stay set when a frame was accepted in RX1/RX2; otherwise LMIC.rssi and LMIC.snr are old
            if (LMIC.txrxFlags & (TXRX_DNW1 | TXRX_DNW2)) {
                instance->updateDownlinkSignal();
            }

            // Process downlink if data was received
            if (LMIC.dataLen > 0) {
                ESP_LOGD(LogTag, "EV_RECEIVED_DOWNLINK");

                // Execute the callback of this instance, if one was set, with received data
                if (instance->_downlinkCallback) {
                    // FPort is in LMIC.frame[LMIC.dataBeg - 1]
                    int fport = (LMIC.dataBeg > 0) ? LMIC.frame[LMIC.dataBeg - 1] : 0;

                    // Execute callback with received data (data starts at LMIC.frame + LMIC.dataBeg and has length LMIC.dataLen)
                    instance->_downlinkCallback(fport, LMIC.frame + LMIC.dataBeg, LMIC.dataLen);
                }
            }

            // Mark the uplink completed only after delivering the downlink, so whoever waits for it already sees it
            instance->_isLastUplinkCompleted = true;
            break;

        case EV_LOST_TSYNC:
            ESP_LOGW(LogTag, "EV_LOST_TSYNC");
            break;

        case EV_RESET:
            ESP_LOGD(LogTag, "EV_RESET");
            break;

        case EV_RXCOMPLETE:
            // Increment downlink sequence number and log event
            RtcState.sequencialNumberDn = LMIC.seqnoDn;

            ESP_LOGD(LogTag, "EV_RXCOMPLETE");
            break;

        case EV_LINK_DEAD:
            ESP_LOGW(LogTag, "EV_LINK_DEAD");
            break;

        case EV_LINK_ALIVE:
            ESP_LOGD(LogTag, "EV_LINK_ALIVE");
            break;

        case EV_TXSTART:
            // LMIC clears its own attempt counter (txCnt) before EV_TXCOMPLETE
            if (instance->_isConfirmedUplinkPending) {
                instance->_confirmedUplinkAttempts++;
            }
            ESP_LOGD(LogTag, "EV_TXSTART");
            break;

        case EV_TXCANCELED:
            ESP_LOGW(LogTag, "EV_TXCANCELED");
            break;

        case EV_RXSTART:
            // Critical timing of the RX window, must return right away
            break;

        case EV_JOIN_TXCOMPLETE:
            ESP_LOGW(LogTag, "EV_JOIN_TXCOMPLETE: no JoinAccept");
            break;

        default:
            ESP_LOGW(LogTag, "UNKNOWN_EVENT : %u", (unsigned) ev);
            break;
    }

    xSemaphoreGiveRecursive(instance->_lmicMutex);
}

bool LoRaWAN::isClockSyncDue() const {
    // System clock in Unix seconds (UTC); it restarts near 0 (1970) after a power-on and keeps counting in deep sleep
    const time_t now = time(nullptr);

    // Before 2024 the clock was never set
    if (now < ClockSyncedMinEpoch) {
        ESP_LOGD(LogTag, "Clock never synced, requesting network time");
        return true;
    }

    // Behind the last sync the clock went backwards
    if (now < RtcLastClockSync) {
        ESP_LOGW(LogTag, "Clock behind the last sync, requesting network time");
        return true;
    }

    // Synced and moving forward: resync after the configured interval (0 = every join or wake up) to correct the drift of the RTC oscillator in deep sleep
    return (now - RtcLastClockSync) >= static_cast<time_t>(_clockResyncIntervalSec);
}

// DeviceTimeAns callback: sets the system clock (UTC) from the network time
void LoRaWAN::onNetworkTime(void* userData, int flagSuccess) {
    LoRaWAN* instance = static_cast<LoRaWAN*>(userData);

    xSemaphoreTakeRecursive(instance->_lmicMutex, portMAX_DELAY);

    do {
        // No DeviceTimeAns in the RX windows of this uplink: keep the clock as it is
        if (!flagSuccess) {
            ESP_LOGW(LogTag, "Network time not received, clock not synced");
            break;
        }

        // DeviceTimeAns received, but LMIC has no valid time reference for it
        lmic_time_reference_t reference;
        if (LMIC_getNetworkTimeReference(&reference) <= 0) {
            ESP_LOGW(LogTag, "Network time reference not available in LMIC, clock not synced");
            break;
        }

        // Local time elapsed since tLocal (end of our uplink), converted from LMIC ticks to ms
        const int32_t elapsedMs = osticks2ms(os_getTime() - reference.tLocal);

        /*
            tNetwork: whole GPS seconds (since 1980-01-06) at tLocal; LMIC already moved tLocal back by the 1/256 s fraction.
            + GpsToUnixEpochOffsetSec: shifts the count from the GPS epoch to the Unix epoch (1970-01-01).
            - GpsUtcLeapSeconds: GPS does not count leap seconds, so it is 18 s ahead of UTC.
            * 1000 + elapsedMs: converts to ms and adds the time since tLocal, because the answer arrives after the instant it describes.
        */
        const int64_t unixMs = (static_cast<int64_t>(reference.tNetwork) + GpsToUnixEpochOffsetSec - GpsUtcLeapSeconds) * 1000 + elapsedMs;

        // Sanity check: a result before 2024 means a wrong answer, never set the clock with it
        if (unixMs / 1000 < ClockSyncedMinEpoch) {
            ESP_LOGW(
                LogTag, "Network time rejected (epoch %lld), clock not synced",
                static_cast<long long>(unixMs / 1000)
            );
            break;
        }

        // settimeofday() takes whole seconds plus microseconds: the ms remainder goes to tv_usec as a multiple of 1000
        struct timeval now;
        now.tv_sec = static_cast<time_t>(unixMs / 1000);
        now.tv_usec = static_cast<suseconds_t>((unixMs % 1000) * 1000);
        if (settimeofday(&now, nullptr) != 0) {
            ESP_LOGW(LogTag, "Failed to set the system clock");
            break;
        }

        // Saved in RTC memory, so isClockSyncDue() knows when the last sync happened even after deep sleep
        RtcLastClockSync = now.tv_sec;
        ESP_LOGI(
            LogTag, "Clock synced from network time: epoch=%lld UTC",
            static_cast<long long>(now.tv_sec)
        );
    } while(0);

    xSemaphoreGiveRecursive(instance->_lmicMutex);
}

bool LoRaWAN::replaceScheduledPoll(uint8_t packetSize) {
    bool replaced = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Only with ADR: without it, the empty uplink of LMIC goes out before the next one
    if (_adrMode && (LMIC.opmode & OP_POLL)) {
        // The MAC answers go in the same frame: raise the data rate until both fit, as LMIC does for the payload alone
        const size_t frameSize = OFF_DAT_OPTS + LMIC.pendMacLen + ExtraMacAnswersMaxSize + FramePortAndMicSize + packetSize;
        dr_t dataRate = LMIC.datarate;
        while (dataRate < AU915_DR_SF7 && frameSize > LMICbandplan_maxFrameLen(dataRate)) {
            dataRate++;
        }

        // Changes only the data rate, the power set by the ADR stays
        if (dataRate != LMIC.datarate) {
            ESP_LOGD(LogTag, "Data rate raised from DR%u to DR%u to fit the MAC answers", LMIC.datarate, dataRate);
            LMIC_setDrTxpow(dataRate, KEEP_TXPOW);
        }

        // LMIC refuses a new uplink while the poll is scheduled; pendMacData stays and goes with the uplink
        LMIC.opmode &= ~OP_POLL;
        replaced = true;
        ESP_LOGD(LogTag, "Scheduled poll replaced by the uplink: MAC answers=%u bytes", LMIC.pendMacLen);
    }

    xSemaphoreGiveRecursive(_lmicMutex);

    return replaced;
}

// Function to send LoRaWAN packet
bool LoRaWAN::sendPacket(uint8_t fPort, const uint8_t* data, uint8_t packetSize, bool confirmed) {
    bool queued = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        // Last uplink is not completed yet
        _isLastUplinkCompleted = false;

        // Set before queueing: LMIC may fire EV_TXSTART inside LMIC_setTxData2()
        _isConfirmedUplinkPending = confirmed;
        _confirmedUplinkAttempts = 0;

        // Frees LMIC for this uplink when only an empty one is scheduled; saved to schedule it again on failure
        const bool pollReplaced = this->replaceScheduledPoll(packetSize);

        // Prepare upstream data transmission at the next possible time.
        lmic_tx_error_t error = LMIC_setTxData2(
            fPort,
            const_cast<uint8_t*>(data),
            packetSize,
            static_cast<uint8_t>(confirmed)
        );

        // Packet not queued: there is no EV_TXCOMPLETE to wait for
        if (error != LMIC_ERROR_SUCCESS) {
            _isLastUplinkCompleted = true;
            _isConfirmedUplinkPending = false;
            ESP_LOGE(LogTag, "EV_PACKET_NOT_QUEUED: error %d", error);

            // The network still waits for the frame of the poll
            if (pollReplaced) {
                LMIC_sendAlive();
            }
            break;
        }
        ESP_LOGD(LogTag, "EV_PACKET_QUEUED");

        queued = true;
    } while(0);

    xSemaphoreGiveRecursive(_lmicMutex);

    return queued;
}

/*=========================================== LoRaWAN class ==============================================*/

LoRaWAN::LoRaWAN(SPIClass* spiHandler): _spiHandler(spiHandler) {
    // Recursive: public methods call each other (e.g. iniciateJoin() -> loop()) holding the mutex
    _lmicMutex = xSemaphoreCreateRecursiveMutex();
    if (_lmicMutex == NULL) {
        ESP_LOGE(LogTag, "Failed to create the LMIC mutex");
    }
}

void LoRaWAN::setRadioCommunicationPins(uint8_t LoRaMiso, uint8_t LoRaMosi, uint8_t LoRaSck, uint8_t LoRaSs) {
    // Store pin values to be used during configure()
    _LoRaMiso = LoRaMiso;
    _LoRaMosi = LoRaMosi;
    _LoRaSck = LoRaSck;
    _LoRaSs = LoRaSs;
}

void LoRaWAN::setKeys(const uint8_t* appEui, const uint8_t* devEui, const uint8_t* appKey) {
    // Copy keys to global variables to be used in os_getArtEui, os_getDevEui and os_getDevKey functions
    memcpy(RtcOtaaKeys.appEui, appEui, 8);
    memcpy(RtcOtaaKeys.devEui, devEui, 8);
    memcpy(RtcOtaaKeys.appKey, appKey, 16);
}

void LoRaWAN::setConfirmedMode(bool confirmedMode) {
    _confirmedMode = confirmedMode;
}

bool LoRaWAN::setSubBand(uint8_t subBand) {
    if (subBand >= 1 && subBand <= SUB_BAND_COUNT) {
        _subBand = subBand;
        return true;
    } else {
        ESP_LOGE(LogTag, "Sub-band %u rejected: must be 1 to %u", subBand, SUB_BAND_COUNT);
        return false;
    }
}

void LoRaWAN::applySubBand() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    LMIC_selectSubBand(_subBand - 1);
    ESP_LOGD(LogTag, "AU915 sub-band %u selected", _subBand);

    xSemaphoreGiveRecursive(_lmicMutex);
}

bool LoRaWAN::setFPort(uint8_t fPort) {
    // A rejected fPort leaves 0, so uplink() drops instead of reusing the previous one; CLOCK_SYNC_FPORT is never accepted
    _port = 0;

    if (fPort >= 1 && fPort <= MAX_APPLICATION_FPORT) {
        _port = fPort;
    }

    return _port != 0;
}

bool LoRaWAN::sendClockSyncUplink() {
    bool sent = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    if (isClockSyncDue()) {
        // One byte: an uplink without payload carries no FPort. The FPort and packet size of the application stay as they are
        const uint8_t packet[1] = {0};

        // Only this uplink carries the DeviceTimeReq; the answer arrives in its RX windows
        LMIC_requestNetworkTime(LoRaWAN::onNetworkTime, this);

        // Never confirmed: the retries would delay the join and count as an application uplink
        if (this->sendPacket(CLOCK_SYNC_FPORT, packet, sizeof(packet), false)) {
            ESP_LOGI(LogTag, "Clock sync uplink queued on fPort %u", CLOCK_SYNC_FPORT);

            // Called from the task that owns loop(): run LMIC here until EV_TXCOMPLETE closes the RX windows
            while (!this->isTxReady()) {
                this->loop();
                vTaskDelay(pdMS_TO_TICKS(1));
            }
            sent = true;
        } else {
            // Cancels the pending DeviceTimeReq, so it does not ride on the next application uplink
            LMIC.txDeviceTimeReqState = lmic_RequestTimeState_idle;
            ESP_LOGW(LogTag, "Clock sync uplink not queued, the first uplink keeps the drifted clock");
        }
    } else {
        ESP_LOGD(LogTag, "Clock sync uplink skipped: resync not due");
        sent = true;
    }

    xSemaphoreGiveRecursive(_lmicMutex);

    return sent;
}

void LoRaWAN::setPacketSize(uint16_t packetSize) {
    _packetSize = packetSize;
}

bool LoRaWAN::configure(uint8_t spreadFactor, uint32_t txPower, bool adrMode, bool checkLinkMode, uint32_t clockResyncIntervalSec) {
    bool configured = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        _clockResyncIntervalSec = clockResyncIntervalSec;

        // Keep radio pins in wake-up mode
        if (!this->unlockRadioPinsAfterSleep()) {
            ESP_LOGE(LogTag, "Configuration aborted: radio pins still locked");
            break;
        }

        // Initialize SPI
        _spiHandler->begin(_LoRaSck, _LoRaMiso, _LoRaMosi, _LoRaSs);

        // Save adrMode for later use in saveStates and restoreStates
        _adrMode = adrMode;

        // Saved to be applied again after the join (EV_JOINED)
        _dataRate = spreadFactor;
        _txPower = static_cast<int8_t>(txPower);

        // Initialize LMIC
        os_init();
        LMIC_reset();

        // Without the event handler no join or uplink would ever complete
        if (!LMIC_registerEventCb(LoRaWAN::onLmicEvent, this)) {
            ESP_LOGE(LogTag, "Failed to register the LMIC event handler (LMIC_ENABLE_user_events disabled)");
            break;
        }

        // Set Session keys, Netid and Devaddr if already joined (after deep sleep reset)
        if (RtcState.isJoined) {
            LMIC_setSession(RtcSessionKeys.netId, RtcSessionKeys.devAddr, RtcSessionKeys.nwkKey, RtcSessionKeys.artKey);
            this->restoreStates();
            ESP_LOGD(LogTag, "Restored session keys and LMIC states from RTC memory");
        }

        // LMIC_reset sets the AU915 default TX params (dwell time on)
        applyDwellTime();

        // The configured sub-band replaces the channels of the session: LMIC_reset() and LMIC_setSession() enable the whole band
        this->applySubBand();

        // RX2 frequency of AU915, the network server must use the same one
        LMIC.dn2Freq = 923300000;

        // RX2 data rate: DR8 = SF12/500 kHz. AU915_DR_SF12 would be DR0 (SF12/125 kHz)
        LMIC.dn2Dr = AU915_DR_SF12CR;

        // Wider RX windows for the ESP32 clock, or the join accept may be missed
        LMIC_setClockError(MAX_CLOCK_ERROR * 1 / 100);

        // Let the network adjust the data rate and power only if the application asked for it
        LMIC_setAdrMode(adrMode);

        // Link check validation, LMIC enables it during the join
        LMIC_setLinkCheckMode(checkLinkMode);

        // With ADR, a restored session keeps the network data rate and power unless the configured SF or power changed
        if (RtcState.isJoined && adrMode) {
            if (RtcState.configuredDataRate == spreadFactor && RtcState.configuredTxPower == _txPower) {
                ESP_LOGD(LogTag, "Data rate DR%u and power %d dBm restored from RTC memory (ADR)", LMIC.datarate, LMIC.adrTxPow);
            } else {
                ESP_LOGI(
                    LogTag, "Configured data rate or power changed to DR%u and %d dBm, replacing DR%u and %d dBm restored from RTC memory",
                    spreadFactor, _txPower, LMIC.datarate, LMIC.adrTxPow
                );
                LMIC_setDrTxpow(spreadFactor, _txPower);
            }
        } else {
            LMIC_setDrTxpow(spreadFactor, _txPower);
        }
        RtcState.configuredDataRate = spreadFactor;
        RtcState.configuredTxPower = _txPower;

        configured = true;
    } while(0);

    xSemaphoreGiveRecursive(_lmicMutex);

    return configured;
}

void LoRaWAN::loop() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Process LMIC events
    os_runloop_once();

    xSemaphoreGiveRecursive(_lmicMutex);
}

bool LoRaWAN::hasValidSession() {
    u4_t netid = 0;
    devaddr_t devaddr = 0;
    u1_t nwkKey[16] = {0};
    u1_t artKey[16] = {0};
    bool hasNwkKey = false;
    bool hasArtKey = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Get session keys
    LMIC_getSessionKeys(&netid, &devaddr, nwkKey, artKey);
    const bool isJoining = (LMIC.opmode & OP_JOINING) != 0;

    xSemaphoreGiveRecursive(_lmicMutex);

    // Check if session keys are valid (not all zeros) and op is not joining
    for (size_t i = 0; i < 16; ++i) {
        hasNwkKey = hasNwkKey || (nwkKey[i] != 0);
        hasArtKey = hasArtKey || (artKey[i] != 0);
    }
    return (devaddr != 0) && hasNwkKey && hasArtKey && !isJoining;
}

bool LoRaWAN::iniciateJoin() {
    bool joined = false;

    // Held for the whole join: loop() takes it again (recursive) and no other task touches LMIC meanwhile
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        // Joined before the deep sleep: a valid session restored from RTC memory skips the join
        if (RtcState.isJoined) {
            if (this->hasValidSession()) {
                ESP_LOGD(LogTag, "Join skipped: valid session restored from RTC memory");
                joined = true;
                break;
            } else {
                ESP_LOGW(LogTag, "Session restored from RTC memory is not valid, joining again");
            }
        } else {
            ESP_LOGD(LogTag, "No session in RTC memory, joining");
        }

        // Start join procedure
        ESP_LOGD(LogTag, "Starting join procedure");
        RtcState.isJoined = false;
        _isJoinFailed = false;

        // Returns 0 when LMIC already has a DevAddr: no EV_JOINED or EV_JOIN_FAILED would end the wait below
        if (!LMIC_startJoining()) {
            ESP_LOGE(LogTag, "Join not started: LMIC already has a session");
            break;
        }

        // Wait until joined or until all join attempts are exhausted (EV_JOIN_FAILED)
        while (!RtcState.isJoined && !_isJoinFailed) {
            this->loop();
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        if (_isJoinFailed) {
            ESP_LOGE(LogTag, "Join failed: all join attempts exhausted");
            break;
        }

        // EV_JOINED came, but LMIC did not keep a usable session
        if (!this->isConnected()) {
            ESP_LOGE(LogTag, "Join accepted, but the LMIC session is not valid");
            break;
        }

        joined = true;
    } while(0);

    // Both success paths (join and session restored from RTC memory) correct the clock before the first application uplink
    if (joined) {
        this->sendClockSyncUplink();
    } else {
        ESP_LOGD(LogTag, "Clock sync uplink skipped: not joined");
    }

    xSemaphoreGiveRecursive(_lmicMutex);

    return joined;
}

bool LoRaWAN::isConnected() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Check if there is a valid LMIC session.
    const bool connected = this->hasValidSession() && RtcState.isJoined;

    xSemaphoreGiveRecursive(_lmicMutex);

    return connected;
}

bool LoRaWAN::uplink(const uint8_t* data) {
    bool queued = false;

    // Waits without the mutex: the RX windows of the last uplink only close while loop() runs
    this->waitUplinkCompleted();

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        // Only setFPort() sets an application fPort; 0 means none was set or the last one was rejected
        if (_port < 1 || _port > MAX_APPLICATION_FPORT) {
            ESP_LOGE(
                LogTag, "Uplink dropped: no application fPort set (1 to %u; %u is reserved for clock sync)",
                MAX_APPLICATION_FPORT, CLOCK_SYNC_FPORT
            );
            break;
        }

        // Another task may have sent an uplink between the wait and the mutex
        if (LMIC.opmode & OP_TXRXPEND) {
            ESP_LOGE(LogTag, "Uplink dropped: LMIC still has a TX/RX pending");
            break;
        }

        if (!_isLastUplinkCompleted) {
            ESP_LOGE(LogTag, "Uplink dropped: last uplink did not finish its RX windows");
            break;
        }

        if (data == nullptr || _packetSize > MAX_LEN_PAYLOAD) {
            ESP_LOGE(LogTag, "Uplink dropped: null data or size %u over %d bytes", _packetSize, MAX_LEN_PAYLOAD);
            break;
        }

        // LMIC copies the data to its own buffer
        queued = this->sendPacket(_port, data, static_cast<uint8_t>(_packetSize), _confirmedMode);

        // The payload of this unconfirmed uplink may already carry the last attempts, the next ones must not repeat them
        if (queued && !_confirmedMode) {
            RtcState.uplinkAttemptsValid = false;
        }
    } while(0);

    xSemaphoreGiveRecursive(_lmicMutex);

    return queued;
}

bool LoRaWAN::isLastUplinkCompleted() {
    return _isLastUplinkCompleted;
}

bool LoRaWAN::isTxReady() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // OP_POLL and OP_TXDATA: LMIC still has its own uplink scheduled and would refuse a new one (TX_BUSY)
    // With ADR, OP_POLL does not block: sendPacket() replaces the poll, or each LinkADRReq would delay the uplinks
    const u2_t busyModes = OP_TXDATA | OP_TXRXPEND | (_adrMode ? 0 : OP_POLL);
    const bool ready = !(LMIC.opmode & busyModes) && _isLastUplinkCompleted;

    xSemaphoreGiveRecursive(_lmicMutex);

    return ready;
}

void LoRaWAN::waitUplinkCompleted() {
    // Wait until EV_TXCOMPLETE closes the RX windows of the last uplink
    while (!this->isTxReady()) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void LoRaWAN::setCallback(LoRaWANCallback callback){
    _downlinkCallback = callback;
}

void LoRaWAN::saveStates() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Save LMIC states in RTC memory
    RtcState.sequencialNumberUp = LMIC.seqnoUp;
    RtcState.sequencialNumberDn = LMIC.seqnoDn;

    // Saved even without ADR, because the next configure() may enable it
    RtcState.dataRate = LMIC.datarate;
    RtcState.txPower = LMIC.adrTxPow;

    // Save RX2 parameters
    RtcState.dn2Dr = LMIC.dn2Dr;
    RtcState.dn2Freq = LMIC.dn2Freq;

    xSemaphoreGiveRecursive(_lmicMutex);
}

void LoRaWAN::restoreStates() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Recovery of LMIC states from RTC memory
    LMIC.seqnoUp = RtcState.sequencialNumberUp;
    LMIC.seqnoDn = RtcState.sequencialNumberDn;

    // Restore dn2Dr and dn2Freq only if ADR is enabled, because they are used in the ADR algorithm
    if (_adrMode) {
        // Restore ADR states
        LMIC.datarate = RtcState.dataRate;
        // LMIC_reset() clears adrTxPow, the limit of the transmission power; txpow is rewritten by the band plan in every uplink
        LMIC.adrTxPow = RtcState.txPower;

        // Restore RX2 parameters
        LMIC.dn2Dr = RtcState.dn2Dr;
        LMIC.dn2Freq = RtcState.dn2Freq;
    }

    xSemaphoreGiveRecursive(_lmicMutex);
}

bool LoRaWAN::lockRadioPinsForSleep() {
    bool locked = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        // NSS is active low: HIGH keeps the SX1276 deselected, ignoring noise on the SPI lines
        digitalWrite(LORA_SS, HIGH);

        // RST is active low: HIGH keeps the SX1276 out of reset, a reset would leave sleep mode for standby
        digitalWrite(LORA_RST, HIGH);

        // Latch the pads at the current level: writes (including SPI NSS toggling) are ignored, so no radio access after this
        if (gpio_hold_en((gpio_num_t)LORA_SS) != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to lock SS pin %d", LORA_SS);
            break;
        }

        if (gpio_hold_en((gpio_num_t)LORA_RST) != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to lock RST pin %d", LORA_RST);
            break;
        }

        // Keep the hold of digital (non-RTC) pads, as GPIO18, during deep sleep
        gpio_deep_sleep_hold_en();

        locked = true;
    } while(0);

    xSemaphoreGiveRecursive(_lmicMutex);

    return locked;
}

bool LoRaWAN::unlockRadioPinsAfterSleep() {
    bool unlocked = false;

    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    do {
        // The hold survives the wake-up reset: without releasing it, LMIC cannot drive NSS/RST
        if (gpio_hold_dis((gpio_num_t)LORA_SS) != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to unlock SS pin %d", LORA_SS);
            break;
        }

        if (gpio_hold_dis((gpio_num_t)LORA_RST) != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to unlock RST pin %d", LORA_RST);
            break;
        }

        // Disable the deep sleep hold of digital pads until the next lockRadioPinsForSleep()
        gpio_deep_sleep_hold_dis();

        unlocked = true;
    } while(0);

    xSemaphoreGiveRecursive(_lmicMutex);

    return unlocked;
}

void LoRaWAN::setRadioStandby() {
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    const ostime_t activationTicks = lmic_hal_setModuleActive(1);
    if (activationTicks > 0) {
        lmic_hal_waitUntil(os_getTime() + activationTicks);
    }

    u1_t opMode = 0;
    lmic_hal_spi_read(RadioRegOpMode, &opMode, 1);
    opMode = (opMode & ~RadioOpModeMask) | RadioOpModeStandby;
    lmic_hal_spi_write(RadioRegOpMode | RadioSpiWriteMask, &opMode, 1);

    u1_t actualOpMode = 0;
    lmic_hal_spi_read(RadioRegOpMode, &actualOpMode, 1);
    if ((actualOpMode & RadioOpModeMask) == RadioOpModeStandby) {
        ESP_LOGD(LogTag, "SX1276 in Standby during deep sleep: RegOpMode=0x%02X", actualOpMode);
    } else {
        ESP_LOGW(LogTag, "SX1276 Standby not confirmed before deep sleep: RegOpMode=0x%02X", actualOpMode);
    }

    xSemaphoreGiveRecursive(_lmicMutex);
}

void LoRaWAN::sleepDevice(unsigned long sleepDurationMs, bool radioOnInSleep){
    // Set a timer to wake up the device after the specified sleep duration (in milliseconds)
    if (sleepDurationMs > 0) {
        if (esp_sleep_enable_timer_wakeup(sleepDurationMs * 1000ULL) != ESP_OK) {
            ESP_LOGE(LogTag, "Failed to set the wake-up timer of %lu ms, device not put to sleep", sleepDurationMs);
            return;
        }
    } else {
        ESP_LOGW(LogTag, "No sleep duration: device sleeps until an external wake-up");
    }

    // Wait for uplink to be completed before sleep, without the mutex (no-op if the caller already waited)
    this->waitUplinkCompleted();

    // Never given back: no task may use LMIC from here on, and the deep sleep reset clears it
    xSemaphoreTakeRecursive(_lmicMutex, portMAX_DELAY);

    // Save LMIC states in RTC memory only after the RX windows, so seqnoDn includes any received downlink
    this->saveStates();

    // Cancel LoRaWAN tasks and put the radio in sleep mode (SPI write, needs NSS free)
    LMIC_shutdown();

    if (radioOnInSleep) {
        this->setRadioStandby();
    } else {
        ESP_LOGD(LogTag, "SX1276 in Sleep during deep sleep");
    }

    // Lock radio pins only after selecting the radio sleep mode, the lock blocks SPI transfers
    if (!this->lockRadioPinsForSleep()) {
        ESP_LOGW(LogTag, "Entering deep sleep with radio pins unlocked");
    }

    // Enter deep sleep
    esp_deep_sleep_start();
}

LoRaWAN::LoRaWANState LoRaWAN::getDeviceState(){
    return RtcState;
}
