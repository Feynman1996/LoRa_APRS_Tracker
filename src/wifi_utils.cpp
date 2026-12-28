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

#include <esp_system.h>
#include <logger.h>
#include <WiFi.h>
#include "configuration.h"
#include "web_utils.h"
#include "display.h"

extern      Configuration       Config;
extern      logging::Logger     logger;

uint32_t    noClientsTime        = 0;


namespace WIFI_Utils {

    void startAutoAP() {
        WiFi.mode(WIFI_MODE_NULL);
        WiFi.mode(WIFI_AP);
        WiFi.softAP("LoRaTracker-AP", Config.wifiAP.password);
        #ifdef RPC_MicroTracker
            digitalWrite(15, LOW);    // Led WiFI
        #endif
    }

    void checkIfWiFiAP() {
        bool isManualOrDefaultAP = (Config.wifiAP.active || Config.beacons[0].callsign == "NOCALL-7");
        bool isPowerOnAutoAP     = (!isManualOrDefaultAP && esp_reset_reason() == ESP_RST_POWERON);

        if (isManualOrDefaultAP || isPowerOnAutoAP) {
            displayShow(" LoRa APRS", "    ** WEB-CONF **","", "WiFiAP:LoRaTracker-AP", "IP    :   192.168.4.1","");
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "WebConfiguration Started!");
            startAutoAP();
            WEB_Utils::setup();

            bool clientConnected = false;
            noClientsTime = millis();

            while (true) {
                if (WiFi.softAPgetStationNum() > 0) {
                    clientConnected = true;
                    noClientsTime = 0;
                } else {
                    if (isPowerOnAutoAP) {
                        // 非默认呼号上电 30 秒窗口：
                        // 30 秒内从未有客户端连接 -> 关闭热点并软件重启，重启后直接进入 LoRa/蓝牙流程
                        // 30 秒内只要有客户端连过 -> 保持 Web 配置状态，不再退出
                        if (!clientConnected && (millis() - noClientsTime) > 30 * 1000) {
                            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "No client in 30s, starting normal mode...");
                            displayShow("", "", "  STOPPING WiFi AP", 1000);
                            #ifdef RPC_MicroTracker
                                digitalWrite(15, HIGH);    // Led WiFI
                            #endif
                            WiFi.softAPdisconnect(true);
                            WiFi.mode(WIFI_OFF);
                            delay(200);
                            ESP.restart();
                        }
                    } else {
                        // 默认呼号(NOCALL-7)或手动开启热点：保留原版 2 分钟无连接自动停止逻辑
                        if (noClientsTime == 0) {
                            noClientsTime = millis();
                        } else if ((millis() - noClientsTime) > 2 * 60 * 1000) {
                            logger.log(logging::LoggerLevel::LOGGER_LEVEL_WARN, "Main", "WebConfiguration Stopped!");
                            displayShow("", "", "  STOPPING WiFi AP", 2000);
                            #ifdef RPC_MicroTracker
                                digitalWrite(15, HIGH);    // Led WiFI
                            #endif
                            Config.wifiAP.active = false;
                            Config.writeFile();
                            WiFi.softAPdisconnect(true);
                            ESP.restart();
                        }
                    }
                }
                delay(10);
            }
        } else {
            WiFi.mode(WIFI_OFF);
            logger.log(logging::LoggerLevel::LOGGER_LEVEL_DEBUG, "Main", "WiFi controller stopped");
        }
    }
}
