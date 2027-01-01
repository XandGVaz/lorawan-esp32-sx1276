#ifndef LORAWAN_HPP
#define LORAWAN_HPP

#include <Arduino.h>
#include <SPI.h>
#include <lmic.h>
#include <hal/hal.h>
#include "config.h"

#if !defined(CFG_au915)
#error "This library supports only the AU915 region: add -DCFG_au915=1 and -DARDUINO_LMIC_PROJECT_CONFIG_H_SUPPRESS to build_flags"
#endif
#if !defined(CFG_sx1276_radio)
#error "This library supports only the SX1276 radio: add -DCFG_sx1276_radio=1 to build_flags"
#endif

/**
 * @class LoRaWAN
 * @brief LoRaWAN Class A device for an ESP32 with an SX1276 radio in the AU915 region, on top of the MCCI LMIC library. It provides methods for configuring the LoRaWAN client, joining the network, sending uplinks, processing events and putting the device to sleep. This class is used as a wrapper around the LMIC library to simplify its usage in the main application code.
 * @note Use a single instance: LMIC and the session kept in RTC memory are global.
 */
class LoRaWAN{
  public:
    /** @brief FPort reserved for the clock sync uplink; application uplinks cannot use it. */
    static constexpr uint8_t CLOCK_SYNC_FPORT = 222;

    /** @brief Last FPort application uplinks may use (1 to MAX_APPLICATION_FPORT). */
    static constexpr uint8_t MAX_APPLICATION_FPORT = CLOCK_SYNC_FPORT - 1;

    /** @brief AU915 uplink sub-bands: each one has 8 channels of 125 kHz and one of 500 kHz. */
    static constexpr uint8_t SUB_BAND_COUNT = 8;

    /** @brief Sub-band used when none is chosen: channels 8 to 15 and 65. */
    static constexpr uint8_t DEFAULT_SUB_BAND = 2;

    /**
     * @brief Actual state of LMIC, necessary to verify if the device is already joined
     *        after deep sleep reset and LMIC.reset().
     */
    struct LoRaWANState {
        // Geral parameters
        bool isJoined;                 ///< True when the device is already joined, verified after deep sleep reset
        uint32_t sequencialNumberUp;   ///< Uplink sequence number
        uint32_t sequencialNumberDn;   ///< Downlink sequence number
        uint32_t sequencialNumberAck;  ///< Number of confirmed uplinks that were acknowledged by the network

        // ADR parameters
        u1_t dataRate;            ///< Data rate
        s1_t txPower;             ///< Tx power adjusted by the ADR (LMIC.adrTxPow), in dBm
        u1_t configuredDataRate;  ///< Data rate requested by configure(), to detect a new runtime SF
        s1_t configuredTxPower;   ///< Tx power requested by configure(), to detect a new runtime power

        // RX2 parameters
        u1_t dn2Dr;    ///< RX2 downlink data rate
        u4_t dn2Freq;  ///< RX2 downlink frequency, in Hz

        // Signal of the last accepted downlink, converted and checked, ready to send
        bool downlinkSignalValid;  ///< True when the last accepted downlink had RSSI and SNR inside the plausible range
        int downlinkRssi;          ///< RSSI of the last accepted downlink, in dBm
        float downlinkSnr;         ///< SNR of the last accepted downlink, in dB

        // Last confirmed application uplink
        bool uplinkAttemptsValid;  ///< True when uplinkAttempts has the result of a confirmed uplink not followed by an unconfirmed one
        uint8_t uplinkAttempts;    ///< Transmissions until the ACK (1 to 8), 0 when no ACK came after all of them
    };

    /**
     * @brief Session keys, NetID and DevAddr obtained in the join, necessary to restore the session after deep sleep reset.
     */
    struct SessionKeys {
        u4_t netId;         ///< Network ID
        devaddr_t devAddr;  ///< Device address
        u1_t nwkKey[16];    ///< Network session key
        u1_t artKey[16];    ///< Application session key
    };

    /**
     * @brief Keys and EUIs used in the OTAA join.
     */
    struct OtaaKeys {
        uint8_t appEui[8];   ///< Application EUI
        uint8_t devEui[8];   ///< Device EUI
        uint8_t appKey[16];  ///< Application key
    };

    /**
     * @brief Type definition for the callback function that will be called when a downlink is received. The callback function should have the following signature: void callback(int fport, uint8_t* data, int dataLen), where fport is the FPort on which the downlink was received, data is a pointer to the received data, and dataLen
     *        is the length of the received data in bytes.
     */
    using LoRaWANCallback = std::function<void(int, uint8_t*, int)>;

    /**
     * @brief Construct a new LoRaWAN object with the provided SPI handler for communication with the LoRaWAN module.
     * @param spiHandler Pointer to SPIClass instance that will be used for communication with the LoRaWAN module.
     */
    LoRaWAN(SPIClass* spiHandler);

    /**
     * @brief Set the SPI pins of the radio at run time. Applied by the next configure().
     * @note LMIC reads SS, RST and DIO only from the compile-time LORA_SS, LORA_RST and LORA_DIOx, so LoRaSs must be equal to LORA_SS.
     * @param LoRaMiso Pin number for MISO (Master In Slave Out) communication with the LoRaWAN module.
     * @param LoRaMosi Pin number for MOSI (Master Out Slave In) communication with the LoRaWAN module.
     * @param LoRaSck Pin number for SCK (Serial Clock) communication with the LoRaWAN module.
     * @param LoRaSs Pin number for SS (Slave Select) communication with the LoRaWAN module.
     */
    void setRadioCommunicationPins(uint8_t LoRaMiso, uint8_t LoRaMosi, uint8_t LoRaSck, uint8_t LoRaSs);
    /**
     * @brief Set the keys for LoRaWAN authentication and encryption.
     * @param appEui Pointer to the application EUI (Extended Unique Identifier) used for LoRaWAN authentication.
     * @param devEui Pointer to the device EUI (Extended Unique Identifier) used for LoRaWAN authentication.
     * @param appKey Pointer to the application key used for LoRaWAN encryption.
     */
    void setKeys(const uint8_t* appEui, const uint8_t* devEui, const uint8_t* appKey);
    /**
     * @brief Set the confirmed mode for uplinks. If true, the device will request an acknowledgment from the network for each uplink sent.
     * @param confirmedMode Boolean value indicating whether to use confirmed mode (true) or unconfirmed mode (false) for uplinks. Default is false (unconfirmed mode).
     */
    void setConfirmedMode(bool confirmedMode = false);
    /**
     * @brief Set the AU915 sub-band used for uplinks, the one the gateway listens to. Applied by the next configure().
     * @param subBand Sub-band, from 1 to SUB_BAND_COUNT: N uses channels 8 * (N - 1) to 8 * (N - 1) + 7 and channel 63 + N.
     * @return true if the value was accepted, false if it is out of range (the current one is kept).
     */
    bool setSubBand(uint8_t subBand = DEFAULT_SUB_BAND);
    /**
     * @brief Set the FPort for application uplinks. FPort is a field in the LoRaWAN packet that can be used to indicate the type of data being sent.
     * @param fPort FPort value from 1 to MAX_APPLICATION_FPORT; CLOCK_SYNC_FPORT is reserved for the clock sync uplink.
     * @return true if the FPort was set. A rejected FPort clears the current one, so uplink() drops until a valid FPort is set.
     */
    bool setFPort(uint8_t fPort);
    /**
     * @brief Set the packet size for uplinks: uplink() always reads exactly this number of bytes from its buffer.
     * @param packetSize Size of the LoRaWAN packets to be sent (in bytes). Default is 128 bytes.
     */
    void setPacketSize(uint16_t packetSize = 128);
    /** @brief Default interval between network time requests: once a day. */
    static constexpr uint32_t DEFAULT_CLOCK_RESYNC_INTERVAL_SEC = 24 * 60 * 60;

    /**
     * @brief Configure the LoRaWAN client with the specified parameters.
     * @param spreadFactor LMIC data rate constant of the spreading factor, not the number: DR_SF12 (DR0) to DR_SF7 (DR5). Default is DR_SF7.
     * @param txPower Transmission power to be used for LoRaWAN communication (in dBm). Default is 14 dBm. With ADR, the data rate and power set by the
     *        network survive the deep sleep until a different spreadFactor or txPower is requested here.
     * @param adrMode Boolean value indicating whether to use Adaptive Data Rate (ADR) mode. Default is false (ADR disabled).
     * @param checkLinkMode Boolean value indicating whether to enable link check mode. Default is false (link check disabled).
     * @param clockResyncIntervalSec Seconds between network time requests (DeviceTimeReq) once the clock is synced. Only the clock sync uplink sent by iniciateJoin() requests it, so 0 requests it on every join or wake up. Default is once a day.
     * @return true if the radio pins were unlocked, the LMIC event handler was registered and the device was configured, false otherwise.
     */
    bool configure(
        uint8_t spreadFactor = DR_SF7,
        uint32_t txPower = 14,
        bool adrMode = false,
        bool checkLinkMode = false,
        uint32_t clockResyncIntervalSec = DEFAULT_CLOCK_RESYNC_INTERVAL_SEC
    );

    /**
     * @brief Check if the LoRaWAN device has a valid session (joined and has a valid session with the network).
     * @return true if the device has a valid session, false otherwise.
     */
    bool hasValidSession();
    /**
     * @brief Start the join procedure to connect the LoRaWAN device to the network.
     * Blocks until the join succeeds (EV_JOINED) or all join attempts are exhausted (EV_JOIN_FAILED).
     * Once joined, or with a valid session restored, sends the clock sync uplink on CLOCK_SYNC_FPORT when the clock
     * resync is due, and waits for its RX windows, so the clock is corrected before the first application uplink.
     * @return true if the join succeeded (or a valid session was restored), false otherwise. A failed clock sync does not change it.
     */
    bool iniciateJoin();
    /**
     * @brief Check if the LoRaWAN device is connected to the network (joined and has a valid session).
     * @return true if the device is connected to the network, false otherwise.
     */
    bool isConnected();

    /**
     * @brief Process LoRaWAN events. This method should be called in the main loop of the application to allow the LMIC library to handle events such as join procedure, uplink completion, downlink reception, etc.
     */
    void loop();
    /**
     * @brief Send an uplink with the specified payload, on the FPort set by setFPort().
     * @param data Pointer to the data to be sent in the uplink (as a byte array).
     * @return true if the uplink was queued in LMIC, false otherwise (including when no valid application FPort is set).
     */
    bool uplink(const uint8_t* data);
    /**
     * @brief Check if the last uplink has been completed (EV_TXCOMPLETE). In confirmed mode, LoRaWANState::uplinkAttempts tells if it was acknowledged.
     * @return true if the last uplink has been completed, false otherwise.
     */
    bool isLastUplinkCompleted();
    /**
     * @brief Block the calling task until the last uplink has been completed (EV_TXCOMPLETE, including RX windows).
     * Any downlink received in those RX windows has already been delivered to the callback when this returns.
     */
    void waitUplinkCompleted();
    /**
     * @brief Check if a new uplink can be sent right away, without uplink() blocking: no TX/RX pending or scheduled in LMIC and the
     * last uplink completed. The task that runs loop() must check this before uplink() or sleepDevice(), since their
     * waits depend on loop() being called.
     * With ADR, an empty uplink scheduled by LMIC (OP_POLL) does not count: the new uplink replaces it and carries its MAC answers.
     * @return true if the radio is free for a new uplink, false otherwise.
     */
    bool isTxReady();

    /** @brief Set a callback function to be called when a downlink is received.
     *         The callback function should have the following signature: void callback(int fport, uint8_t* packet, int packetSize),
     *         where fport is the FPort of the received downlink, packet is a pointer to the received data (as a byte array), and
     *         packetSize is the size of the received data in bytes.
     * @param callback Function pointer to the callback function to be called when a downlink is received.
     * @note The callback runs inside the LMIC event processing (the task calling loop() or uplink()): packet is only
     *       valid during the call (LMIC reuses its frame buffer) and the callback must not block, or the RX/TX timing breaks.
     *       Copy the data and hand it over to another task.
     */
    void setCallback(LoRaWANCallback callback);

    /**
     * @brief Save the current states of the LMIC library (such as session keys, frame counters, etc.) to RTC memory before putting the device to sleep. This allows the device to restore its state after waking up and continue communication without needing to rejoin the network.
     */
    void saveStates();
    /**
     * @brief Restore the states of the LMIC library from RTC memory after waking up from sleep. This allows the device to continue communication with the network without needing to rejoin.
     */
    void restoreStates();
    /**
     * @brief Hold the radio control pins (SS and RST) at a fixed HIGH level during deep sleep. This keeps the LoRa module deselected and out of reset while the ESP32 is sleeping, preventing floating pins from waking up the radio or corrupting its state.
     * @note Must be called before entering deep sleep. The pins remain latched until unlockRadioPinsAfterSleep() is called.
     * @return true if both pins were locked, false otherwise.
     */
    bool lockRadioPinsForSleep();
    /**
     * @brief Release the hold on the radio control pins (SS and RST) after waking up from deep sleep, allowing them to be driven again for normal SPI communication with the LoRa module.
     * @note Must be called before reconfiguring the radio (e.g., at the beginning of configure()), otherwise the pins stay latched in their sleep state.
     * @return true if both pins were unlocked, false otherwise.
     */
    bool unlockRadioPinsAfterSleep();
    /**
     * @brief Put the LoRaWAN device to sleep. This method should be called when the device needs to enter a low power state to save energy. The device can be woken up by an external event (such as a timer or an interrupt) and will restore its state using the restoreStates() method.
     * @param sleepDurationMs Duration of sleep in milliseconds. If set to 0, the device will sleep indefinitely until an external event wakes it up. If set to a positive value, the device will automatically wake up after the specified duration.
     * @param radioOnInSleep If true, changes the SX1276 from Sleep to Standby after LMIC_shutdown(); if false, keeps it in Sleep.
     * @note Waits for the last uplink to be completed (waitUplinkCompleted()) before saving the LMIC states.
     */
    void sleepDevice(unsigned long sleepDurationMs = 0, bool radioOnInSleep = false);
    /**
     * @brief Get the current state of the LoRaWAN device, including information such as whether it is joined to the network, the current data rate, transmission power, etc. This can be useful for debugging and monitoring the status of the device.
     * @return Copy of the current state.
     */
    LoRaWANState getDeviceState();
  private:
    SPIClass* _spiHandler = NULL;   ///< SPI bus of the radio, given in the constructor
    uint8_t _LoRaMosi = LORA_MOSI;  ///< MOSI pin of the radio
    uint8_t _LoRaMiso = LORA_MISO;  ///< MISO pin of the radio
    uint8_t _LoRaSck = LORA_SCK;    ///< SCK pin of the radio
    uint8_t _LoRaSs = LORA_SS;      ///< Slave select pin of the radio
    bool _adrMode = false;          ///< True when the network adjusts the data rate and power (ADR)
    uint8_t _dataRate = DR_SF7;     ///< Data rate set by configure()
    int8_t _txPower = 14;           ///< Tx power set by configure(), in dBm

    uint16_t _packetSize = 128;                                            ///< Size of the current packet, in bytes
    uint8_t _port = 0;                                                     ///< FPort of the uplinks
    bool _confirmedMode = false;                                           ///< True asks the network for an ACK of each uplink
    uint8_t _subBand = DEFAULT_SUB_BAND;                                   ///< AU915 sub-band in use, from 1 to 8
    bool _isConfirmedUplinkPending = false;                                ///< True from the queueing of a confirmed uplink until its EV_TXCOMPLETE
    uint8_t _confirmedUplinkAttempts = 0;                                  ///< Transmissions (EV_TXSTART) of the pending confirmed uplink
    volatile bool _isLastUplinkCompleted = true;                           ///< True when the last uplink finished its RX1/RX2 windows
    volatile bool _isJoinFailed = false;                                   ///< True when all join attempts of the last join were exhausted
    LoRaWANCallback _downlinkCallback = nullptr;                           ///< Function called for each downlink
    uint32_t _clockResyncIntervalSec = DEFAULT_CLOCK_RESYNC_INTERVAL_SEC;  ///< Seconds between clock syncs
    SemaphoreHandle_t _lmicMutex = NULL;                                   ///< Mutex of every access to LMIC

    /** @brief Enable in LMIC only the channels of the configured AU915 sub-band. */
    void applySubBand();

    /** @brief Put the SX1276 in Standby for the deep sleep of the device and log if the radio confirmed the mode. */
    void setRadioStandby();

    /**
     * @brief Finish the pending confirmed uplink: saves its transmissions in the device state, 0 if it was not acknowledged, and, without ADR,
     * restores the configured data rate and power, since LMIC lowers the data rate in the retries.
     */
    void finishConfirmedUplink();

    /**
     * @brief Save the RSSI (dBm) and the SNR (dB) of the last received frame in the device state. A reading out of the plausible range
     * leaves downlinkSignalValid false.
     */
    void updateDownlinkSignal();

    /**
     * @brief LMIC event handler, registered by configure(). Saves the session after the join, updates the counters and delivers the downlinks
     * to the callback.
     * @param userData Pointer to the LoRaWAN object that registered the handler.
     * @param ev LMIC event.
     * @note Called by LMIC, usually inside loop(): the downlink callback runs in the same task.
     */
    static void onLmicEvent(void* userData, ev_t ev);

    /**
     * @brief With ADR, cancel the empty uplink LMIC scheduled for its MAC answers (OP_POLL), so that the next uplink carries them.
     * Raises the data rate if the payload and the answers do not fit in one frame.
     * @param packetSize Size of the payload of the next uplink, in bytes.
     * @return true if an empty uplink was canceled, false if there was none or ADR is off.
     */
    bool replaceScheduledPoll(uint8_t packetSize);

    /**
     * @brief Queue a packet in LMIC, which copies it. The uplink completes later, in EV_TXCOMPLETE.
     * @param fPort FPort of the uplink.
     * @param data Payload, with packetSize bytes.
     * @param packetSize Size of the payload, in bytes.
     * @param confirmed true to ask the network for an ACK.
     * @return true if the packet was queued, false otherwise.
     */
    bool sendPacket(uint8_t fPort, const uint8_t* data, uint8_t packetSize, bool confirmed);

    /**
     * @brief Check if the system clock must be synced: never set, behind the last sync, or synced longer ago than the resync interval.
     * @return true if the sync is due, false otherwise.
     */
    bool isClockSyncDue() const;

    /**
     * @brief LMIC callback of the network time request (DeviceTimeAns). Sets the system clock (UTC) and saves the time of the sync;
     * the clock is kept if the answer is missing or invalid.
     * @param userData Pointer to the LoRaWAN object that requested the time.
     * @param flagSuccess Different from 0 if the network answered.
     */
    static void onNetworkTime(void* userData, int flagSuccess);

    /**
     * @brief Send the clock sync uplink on CLOCK_SYNC_FPORT, when the clock resync is due, and wait for its RX windows.
     * An application downlink received in those RX windows is delivered to the callback, as with any other uplink.
     * @note Runs LMIC events itself (loop()), so it must be called from the task that owns loop().
     * @return true if the uplink completed or the resync was not due, false if it could not be queued.
     */
    bool sendClockSyncUplink();
};

#endif




