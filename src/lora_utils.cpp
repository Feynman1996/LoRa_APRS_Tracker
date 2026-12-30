/* Copyright (C) 2026 Ricardo Guzman - CA2RXU
 *
 * This file is part of LoRa APRS Tracker.
 *
 * LoRa APRS Tracker is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * LoRa APRS Tracker is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with LoRa APRS Tracker. If not, see <https://www.gnu.org/licenses/>.
 */

#include <RadioLib.h>
#include <logger.h>
#include <SPI.h>
#include "notification_utils.h"
#include "configuration.h"
#include "thermal_utils.h"
#include "board_pinout.h"
#include "lora_utils.h"
#include "display.h"

extern logging::Logger  logger;
extern Configuration    Config;
extern LoraType         *currentLoRaType;
extern uint8_t          loraIndex;
extern int              loraIndexSize;

bool operationDone   = true;
bool transmitFlag    = true;

#define DIFS_SLOTS      2       // Number of secuential CAD slots to consider a free channel to Tx
int     backoffMax      = 4;    // Max Backoff value (number of CAD slots to wait before Tx)
#define CAD_MAX_WAIT_MS 10000   // Max total time waiting for a free channel before Tx anyway
unsigned long cadStartTime = 0;
bool cadNoticeShown = false;

// === E22-400M33S 极窄带(15.63kHz / SF12) 调优参数 ===
// 新版 E22-M 规格书要求 DIO3 TCXO 电压为 2.2V；若为早期批次或想对比频偏，可改为 1.8f
#define E22_TCXO_VOLTAGE     2.2f
#define E22_TCXO_DELAY_US    10000
// 静态频偏软件补偿（单位 Hz，默认 0）：若实测两机存在固定 FreqErr，只在一台设备上填入补偿值
#define LORA_FREQ_OFFSET_HZ  0

#if defined(HAS_SX1262)
    SX1262 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
#endif
#if defined(HAS_SX1268)
    #if defined(LIGHTTRACKER_PLUS_1_0)
        SPIClass loraSPI(FSPI);
        SX1268 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN, loraSPI);
    #else
        SX1268 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
    #endif
#endif
#if defined(HAS_SX1278)
    SX1278 radio = new Module(RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RST_PIN);
#endif
#if defined(HAS_SX1276)
    SX1276 radio = new Module(RADIO_CS_PIN, RADIO_BUSY_PIN, RADIO_RST_PIN);
#endif
#if defined(HAS_LLCC68) //  LLCC68 supports spreading factor only in range of 5-11!
    LLCC68 radio = new Module(RADIO_CS_PIN, RADIO_DIO1_PIN, RADIO_RST_PIN, RADIO_BUSY_PIN);
#endif

#if defined(HAS_SX1278) || defined(HAS_SX1276)
    #define CHIP_MIN_POWER  2       // PA_BOOST (below 2 RadioLib switches to RFO, not wired on most modules)
    #define CHIP_MAX_POWER  20
#else                               // SX1262 / SX1268 / LLCC68
    #define CHIP_MIN_POWER  -9
    #define CHIP_MAX_POWER  22
#endif

#ifndef RADIO_MAX_POWER             // optional per board in board_pinout.h (e.g. 1W PA modules)
    #define RADIO_MAX_POWER CHIP_MAX_POWER
#endif

namespace LoRa_Utils {

    void setFlag(void) {
        operationDone = true;
    }

    float normalizeBandwidthKHz(long bwHz) {
        if (bwHz == 7810 || bwHz == 7800)   return 7.8f;
        if (bwHz == 10420 || bwHz == 10400) return 10.4f;
        if (bwHz == 15630 || bwHz == 15600) return 15.6f;
        if (bwHz == 20830 || bwHz == 20800) return 20.8f;
        if (bwHz == 31250)                  return 31.25f;
        if (bwHz == 41670 || bwHz == 41700) return 41.7f;
        if (bwHz == 62500)                  return 62.5f;
        return (float)bwHz / 1000.0f;
    }

    bool applyNarrowbandLDRO(uint8_t sf, float bwKHz) {
        // LoRa 符号时长 Ts = 2^SF / BW(kHz) (ms)；Ts >= 16.38 ms 时强制开启 LDRO
        float symbolDurationMs = (float)(1UL << sf) / bwKHz;
        bool enableLdro = (symbolDurationMs >= 16.38f);
        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68) || defined(HAS_SX1278) || defined(HAS_SX1276)
            if (enableLdro) {
                radio.forceLDRO(true);
            } else {
                radio.autoLDRO();
            }
        #endif
        return enableLdro;
    }

    int validPower(int requested) {
        const int maxPower = (RADIO_MAX_POWER < CHIP_MAX_POWER) ? RADIO_MAX_POWER : CHIP_MAX_POWER;
        int power = constrain(requested, CHIP_MIN_POWER, maxPower);
        #if defined(HAS_SX1278) || defined(HAS_SX1276)
            if (power > 17 && power < 20) power = 17;   // SX127x PA_BOOST: only 2-17 or 20
        #endif
        return power;
    }

    #if defined(RADIO_MIN_FREQ) && defined(RADIO_MAX_FREQ)     // optional per board in board_pinout.h (e.g. band filtered PA boards)
        bool isFreqOutOfRange() {
            return currentLoRaType->frequency < RADIO_MIN_FREQ || currentLoRaType->frequency > RADIO_MAX_FREQ;
        }

        void showFreqOutOfRange() {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "LoRa", "Freq %ld out of board range (%ld-%ld), Tx blocked!", currentLoRaType->frequency, (long)RADIO_MIN_FREQ, (long)RADIO_MAX_FREQ);
            String freqRange = "only " + String(RADIO_MIN_FREQ / 1000000) + "-" + String(RADIO_MAX_FREQ / 1000000) + " MHz";
            displayShow("ERROR", "Tx Freq out of range", freqRange, 2000);
        }
    #endif

    void setPower(int requested) {      // each LoRa type (EU/WORLD, POLAND, UK, US) has its own power
        int power = validPower(requested);
        if (power != requested) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "LoRa", "Power adjusted: %d -> %d", requested, power);
        }
        int state = radio.setOutputPower(power);
        if (state != RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "LoRa", "setOutputPower failed! State: %d", state);    // log and keep going
        }
        // setOutputPower() 会重置 PA 斜坡时间，外置大功率 PA 需在之后重新设为 800us 平滑起发
        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
            radio.setPaRampTime(RADIOLIB_SX126X_PA_RAMP_800U);
        #endif
    }

    void changeFreq() {
        if(loraIndex >= (loraIndexSize - 1)) {
            loraIndex = 0;
        } else {
            loraIndex++;
        }
        currentLoRaType = &Config.loraTypes[loraIndex];

        float freq = (float)(((double)currentLoRaType->frequency + (double)LORA_FREQ_OFFSET_HZ) / 1000000.0);
        radio.setFrequency(freq);
        radio.setSpreadingFactor(currentLoRaType->spreadingFactor);
        float signalBandwidth = normalizeBandwidthKHz(currentLoRaType->signalBandwidth);
        int bwState = radio.setBandwidth(signalBandwidth);
        radio.setCodingRate(currentLoRaType->codingRate4);
        bool ldroOn = applyNarrowbandLDRO(currentLoRaType->spreadingFactor, signalBandwidth);
        setPower(currentLoRaType->power);

        String loraCountryFreq;
        switch (loraIndex) {
            case 0: loraCountryFreq = "EU/WORLD"; break;
            case 1: loraCountryFreq = "POLAND"; break;
            case 2: loraCountryFreq = "UK"; break;
            case 3: loraCountryFreq = "US"; break;
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa",
            "changeFreq %s | Freq:%.4f MHz (off:%d Hz) SF:%d BW:%.2f kHz(st:%d) CR:4/%d LDRO:%s Pwr:%d",
            loraCountryFreq.c_str(), freq, (int)LORA_FREQ_OFFSET_HZ,
            currentLoRaType->spreadingFactor, signalBandwidth, bwState,
            currentLoRaType->codingRate4, ldroOn ? "ON" : "AUTO", currentLoRaType->power);

        displayShow("LORA FREQ>", "", "CHANGED TO: " + loraCountryFreq, "", "", "", 2000);
        #if defined(RADIO_MIN_FREQ) && defined(RADIO_MAX_FREQ)
            if (isFreqOutOfRange()) showFreqOutOfRange();
        #endif
    }

    void setup() {
        #if defined(LIGHTTRACKER_PLUS_1_0) || defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
            pinMode(RADIO_VCC_PIN,OUTPUT);
            digitalWrite(RADIO_VCC_PIN,HIGH);
        #endif
        #if defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
            pinMode(RADIO_RXEN, OUTPUT);
            digitalWrite(RADIO_RXEN, LOW);  // start setup in Tx mode
        #endif

        logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "LoRa", "Set SPI pins!");
        #if defined(LIGHTTRACKER_PLUS_1_0)
            loraSPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN, RADIO_CS_PIN);
        #else
            SPI.begin(RADIO_SCLK_PIN, RADIO_MISO_PIN, RADIO_MOSI_PIN);
        #endif
        float freq = (float)(((double)currentLoRaType->frequency + (double)LORA_FREQ_OFFSET_HZ) / 1000000.0);
        #if defined(RADIO_HAS_XTAL)
            radio.XTAL = true;
        #endif
        int state = radio.begin(freq);
        if (state == RADIOLIB_ERR_NONE) {
            #if defined(HAS_SX1262) || defined(HAS_SX1268)
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa", "Initializing SX126X ...");
            #else
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa", "Initializing SX127X ...");
            #endif
        } else {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "LoRa", "Starting LoRa failed! State: %d", state);
            while (true);
        }

        // 提前配置 TCXO（不依赖板型宏是否漏写 HAS_TCXO），随后重设频率使 433MHz 镜像校准生效
        #if (defined(HAS_SX1262) || defined(HAS_SX1268)) && !defined(RADIO_HAS_XTAL)
            int tcxoState = radio.setTCXO(E22_TCXO_VOLTAGE, E22_TCXO_DELAY_US);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa", "setTCXO(%.1fV, %dus) state: %d",
                E22_TCXO_VOLTAGE, E22_TCXO_DELAY_US, tcxoState);
            int freqState = radio.setFrequency(freq);
            if (freqState != RADIOLIB_ERR_NONE) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "LoRa", "setFrequency after TCXO failed! State: %d", freqState);
            }
        #endif

        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
            radio.setDio1Action(setFlag);
        #endif
        #if defined(HAS_SX1278) || defined(HAS_SX1276)
            radio.setDio0Action(setFlag, RISING);
        #endif

        radio.setSpreadingFactor(currentLoRaType->spreadingFactor);
        float signalBandwidth = normalizeBandwidthKHz(currentLoRaType->signalBandwidth);
        int bwState = radio.setBandwidth(signalBandwidth);
        radio.setCodingRate(currentLoRaType->codingRate4);
        bool ldroOn = applyNarrowbandLDRO(currentLoRaType->spreadingFactor, signalBandwidth);
        radio.setCRC(true);

        #if defined(RADIO_RXEN) && defined(RADIO_TXEN)
            radio.setRfSwitchPins(RADIO_RXEN, RADIO_TXEN);
        #endif
        #if defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
            radio.setRfSwitchPins(RADIO_RXEN, RADIOLIB_NC);
        #endif

        setPower(currentLoRaType->power);
        #if defined(HAS_SX1278) || defined(HAS_SX1276)
            radio.setCurrentLimit(120); // OCP ceiling for SX127x: ~120mA needed at +20dBm (not a fixed consumption)
        #else                           // SX1262 / SX1268 / LLCC68 (also 1W/2W Ebyte E22 modules)
            radio.setCurrentLimit(140);
        #endif

        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
            radio.setRxBoostedGainMode(true);
        #endif

        #if defined(HAS_TCXO) && !defined(HAS_1W_LORA)
            radio.setDio2AsRfSwitch();
        #endif
        #if defined(TTGO_T_BEAM_1W)
            radio.setDio2AsRfSwitch(true);                          // DIO2 drives the 1W PA
        #endif

        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa",
            "LoRa init done! Freq:%.4f MHz (off:%d Hz) SF:%d BW:%.2f kHz(st:%d) CR:4/%d LDRO:%s Pwr:%d",
            freq, (int)LORA_FREQ_OFFSET_HZ, currentLoRaType->spreadingFactor,
            signalBandwidth, bwState, currentLoRaType->codingRate4,
            ldroOn ? "ON" : "AUTO", currentLoRaType->power);

        #if defined(RADIO_MIN_FREQ) && defined(RADIO_MAX_FREQ)
            if (isFreqOutOfRange()) showFreqOutOfRange();
        #endif
    }

    bool doCAD() {      // CAD (Channel Activity Detection)
        return radio.scanChannel() != RADIOLIB_CHANNEL_FREE;    // false=channel free | true=RADIOLIB_LORA_DETECTED or CAD failed
    }

    bool doDIFS() {
        for (uint8_t i = DIFS_SLOTS; i > 0; i--) {
            if (doCAD()) return false;
        }
        return true;
    }

    bool cadTimedOut() {
        return millis() - cadStartTime > CAD_MAX_WAIT_MS;
    }

    void showCadNotice() {
        if (cadNoticeShown) return;
        cadNoticeShown = true;
        displayShow("<<< CAD >>>", "Waiting for", "free channel...", 0);
    }

    void waitForDIFS() {
        while (!doDIFS()) {
            if (cadTimedOut()) return;
            showCadNotice();
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "LoRa Tx", "CAD/DIFS failed, retry...");
        }
    }

    void doBEB() {
        int backoffCounter = random(1, backoffMax + 1);
        while (backoffCounter > 0) {
            if (cadTimedOut()) return;
            if (doCAD()) {
                showCadNotice();
                waitForDIFS();  // busy channel: freeze backoff and restart DIFS
            } else {
                backoffCounter--;
            }
        }
    }

    void sendNewPacket(const String& newPacket) {
        #if defined(RADIO_MIN_FREQ) && defined(RADIO_MAX_FREQ)
            if (isFreqOutOfRange()) {     // never Tx out of band: BPF/PA would be damaged
                showFreqOutOfRange();
                return;
            }
        #endif
        if (Config.cadActive) {
            cadStartTime = millis();
            cadNoticeShown = false;
            waitForDIFS();  // DIFS (Distributed Inter-Frame Space)
            doBEB();        // BEB  (Binary Exponential Backoff)
            if (cadTimedOut()) {
                logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "LoRa Tx", "CAD timeout, transmitting anyway");
            }
            if (cadNoticeShown) displayShow("<<< TX >>>", "", newPacket, 0);
        }
        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa Tx","---> %s", newPacket.c_str());

        if (Config.ptt.active) {
            digitalWrite(Config.ptt.io_pin, Config.ptt.reverse ? LOW : HIGH);
            delay(Config.ptt.preDelay);
        }
        if (Config.notification.ledTx) {
            #ifdef RPC_MicroTracker
                digitalWrite(Config.notification.ledTxPin, LOW);
            #else
                digitalWrite(Config.notification.ledTxPin, HIGH);
            #endif
        }
        if (Config.notification.buzzerActive && Config.notification.txBeep) NOTIFICATION_Utils::beaconTxBeep();

        #if defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
            digitalWrite(RADIO_RXEN, LOW);
        #endif
        #ifdef FAN_CTRL_PIN
            THERMAL_Utils::onTxStart();
        #endif
        unsigned long txStart = millis();
        int state = radio.transmit("\x3c\xff\x01" + newPacket);
        unsigned long txDuration = millis() - txStart;
        #ifdef FAN_CTRL_PIN
            THERMAL_Utils::onTxEnd();
        #endif
        transmitFlag = true;
        if (state == RADIOLIB_ERR_NONE) {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa Tx", "Tx OK in %lu ms", txDuration);
        } else {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_ERROR, "LoRa Tx", "Tx failed, code %d (after %lu ms)", state, txDuration);
        }

        if (Config.notification.ledTx) {
            #ifdef RPC_MicroTracker
                digitalWrite(Config.notification.ledTxPin, HIGH);
            #else
                digitalWrite(Config.notification.ledTxPin, LOW);
            #endif
        }
        if (Config.ptt.active) {
            delay(Config.ptt.postDelay);
            digitalWrite(Config.ptt.io_pin, Config.ptt.reverse ? HIGH : LOW);
        }
    }

    void wakeRadio() {
        #if defined(HAS_SX1262) || defined(HAS_SX1268) || defined(HAS_LLCC68)
            radio.setRxBoostedGainMode(true);
        #endif
        radio.startReceive();
    }

    ReceivedLoRaPacket receiveFromSleep() {
        ReceivedLoRaPacket receivedLoraPacket;
        String packet = "";
        #if defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
            digitalWrite(RADIO_RXEN, HIGH);
        #endif
        int state = radio.readData(packet);
        if (state == RADIOLIB_ERR_NONE) {
            receivedLoraPacket.text       = packet;
            receivedLoraPacket.rssi       = radio.getRSSI();
            receivedLoraPacket.snr        = radio.getSNR();
            receivedLoraPacket.freqError  = radio.getFrequencyError();
        } else {
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "LoRa Rx", "Sleep Rx failed, code %d | RSSI:%.1f SNR:%.1f FreqErr:%ld Hz",
                state, radio.getRSSI(), radio.getSNR(), (long)radio.getFrequencyError());
        }
        return receivedLoraPacket;
    }

    ReceivedLoRaPacket receivePacket() {
        ReceivedLoRaPacket receivedLoraPacket;
        String packet = "";
        if (operationDone) {
            operationDone = false;
            if (transmitFlag) {
                #if defined(TTGO_T_BEAM_1W) || defined(TTGO_T_BEAM_BPF)
                    digitalWrite(RADIO_RXEN, HIGH);
                #endif
                radio.startReceive();
                transmitFlag = false;
            } else {
                int state = radio.readData(packet);
                float rssi = radio.getRSSI();
                float snr  = radio.getSNR();
                long freqErr = (long)radio.getFrequencyError();
                if (state == RADIOLIB_ERR_NONE) {
                    if(!packet.isEmpty()) {
                        receivedLoraPacket.text       = packet;
                        receivedLoraPacket.rssi       = rssi;
                        receivedLoraPacket.snr        = snr;
                        receivedLoraPacket.freqError  = freqErr;
                        logger.log(logging::LoggerLevel::LOGGER_LEVEL_INFO, "LoRa Rx", "---> %s | RSSI:%.1f SNR:%.1f FreqErr:%ld Hz",
                            packet.substring(3).c_str(), rssi, snr, freqErr);
                    }
                } else {
                    logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "LoRa Rx", "Rx failed, code %d | RSSI:%.1f SNR:%.1f FreqErr:%ld Hz",
                        state, rssi, snr, freqErr);
                }
            }
        }
        return receivedLoraPacket;
    }

    void sleepRadio() {
        radio.sleep();
    }

}
