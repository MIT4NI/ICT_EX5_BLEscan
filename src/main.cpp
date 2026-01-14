#include <Arduino.h>
#include <ArduinoJson.h>
#include <HTTPClient.h>
#include <LiquidCrystal_I2C.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
// --- プロトタイプ宣言追加 ---
void connectWiFi();
bool isWiFiConnected();
void requestReselectToServer();
void buildDeviceJson(const NimBLEAdvertisedDevice& adv, JsonObject obj);
void parseServerResponse(const String& response);
void sendJsonToServer(const String& jsonData);
void sendDeviceListToServer(NimBLEScanResults& results);
void processDataTask(void* pvParameters);

// スキャン時間（ミリ秒）
const int SCAN_MILLISECONDS = 4000;
const int MAX_NOT_FOUND = 5;

const char* WIFI_SSID = "xxx";
const char* WIFI_PASSWORD = "xxx";
const char* SERVER_IP = "xxx";
const int SERVER_PORT = 0;
const char* SERVER_ENDPOINT = "/ble-data";

// デバイス情報を格納する構造体
typedef struct {
    char address[32];
    int rssi;
    char name[32];
    char manufacturer[128];
    char serviceData[128];
    char serviceUUID[64];
    uint8_t payload[64];
    size_t payloadLen;
} DeviceInfo;

enum Status {
    DEVICE_SCANNING,
    TRACKING_TARGET,
};
#define GREEN_LED_PIN 27
#define RED_LED_PIN 26
#define BLUE_LED_PIN 25

// グローバル状態
volatile Status currentStatus = DEVICE_SCANNING;
String targetMacAddress = "";
volatile int notFoundCount = 0;
volatile bool targetFoundInCurrentScan = false;
NimBLEScan* pBLEScan = nullptr;
LiquidCrystal_I2C lcd(
    0x23, 16,
    2);  // set the LCD address to 0x23 for a 16 chars and 2 line display

// キューの定義
static QueueHandle_t deviceInfoQueue = nullptr;
static TaskHandle_t xProcessDataTaskHandle = nullptr;

String toHex(const std::string& s) {
    String out = "";
    char buf[3];
    for (size_t i = 0; i < s.length(); ++i) {
        sprintf(buf, "%02X", (uint8_t)s[i]);
        out += String(buf);
        if (i + 1 < s.length()) out += " ";
    }
    return out;
}
void connectWiFi() {
    Serial.printf("Connecting to WiFi: %s\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi connected!");
        Serial.printf("IP address: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\nWiFi connection failed!");
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("WiFi Failed!");
        while (1) {
            delay(1000);
        }
    }
}

bool isWiFiConnected() { return WiFi.status() == WL_CONNECTED; }

// ============================================================================
// コールバッククラスの定義
// ============================================================================
class MyAdvertisedDeviceCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        // Serial.println("New device found:");
        DeviceInfo info = {};
        strncpy(info.address, advertisedDevice->getAddress().toString().c_str(),
                sizeof(info.address) - 1);
        info.rssi = advertisedDevice->getRSSI();

        if (advertisedDevice->haveName()) {
            strncpy(info.name, advertisedDevice->getName().c_str(),
                    sizeof(info.name) - 1);
        } else {
            strcpy(info.name, "(none)");
        }

        if (advertisedDevice->haveManufacturerData()) {
            std::string m = advertisedDevice->getManufacturerData();
            strncpy(info.manufacturer, toHex(m).c_str(),
                    sizeof(info.manufacturer) - 1);
        } else {
            strcpy(info.manufacturer, "(none)");
        }

        if (advertisedDevice->getServiceDataCount() > 0) {
            std::string sd = advertisedDevice->getServiceData(0);
            strncpy(info.serviceData, toHex(sd).c_str(),
                    sizeof(info.serviceData) - 1);
        } else {
            strcpy(info.serviceData, "(none)");
        }

        if (advertisedDevice->getServiceUUIDCount() > 0) {
            NimBLEUUID su = advertisedDevice->getServiceUUID(0);
            strncpy(info.serviceUUID, su.toString().c_str(),
                    sizeof(info.serviceUUID) - 1);
        } else {
            strcpy(info.serviceUUID, "(none)");
        }

        const std::vector<uint8_t>& payload = advertisedDevice->getPayload();
        info.payloadLen = payload.size();
        if (info.payloadLen > sizeof(info.payload))
            info.payloadLen = sizeof(info.payload);
        memcpy(info.payload, payload.data(), info.payloadLen);

        // キューに送信（失敗時は破棄）
        xQueueSend(deviceInfoQueue, &info, 0);
    }
};
void requestReselectToServer() {
    DynamicJsonDocument doc(64);
    doc["request"] = "reselect";

    String jsonData;
    serializeJson(doc, jsonData);

    Serial.println("Sending reselect request to server:");
    sendJsonToServer(jsonData);
}
void setup() {
    Serial.begin(115200);
    Serial.println("ESP32 BLE Scanner - PlatformIO / Arduino");
    Serial.printf("Starting BLE device init...\n");
    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Initializing...");
    connectWiFi();
    requestReselectToServer();

    // キュー作成（サイズを拡大）
    deviceInfoQueue = xQueueCreate(20, sizeof(DeviceInfo));
    if (deviceInfoQueue == NULL) {
        Serial.println("Failed to create queue!");
        while (1) delay(1000);
    }

    pinMode(GREEN_LED_PIN, OUTPUT);
    pinMode(RED_LED_PIN, OUTPUT);
    pinMode(BLUE_LED_PIN, OUTPUT);
    digitalWrite(GREEN_LED_PIN, LOW);
    digitalWrite(RED_LED_PIN, LOW);
    digitalWrite(BLUE_LED_PIN, LOW);

    NimBLEDevice::init("");
    pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setActiveScan(true);
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(99);
    pBLEScan->setMaxResults(64);  // 最大結果数を設定

    xTaskCreatePinnedToCore(processDataTask, "ProcessDataTask", 8192, NULL, 1,
                            &xProcessDataTaskHandle, 0);

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Select a device");

    Serial.println("Setup done. Starting continuous scans...");
}

void buildDeviceJson(const NimBLEAdvertisedDevice& adv, JsonObject obj) {
    obj["address"] = String(adv.getAddress().toString().c_str());
    obj["rssi"] = adv.getRSSI();

    if (adv.haveName()) {
        obj["name"] = String(adv.getName().c_str());
    }

    if (adv.haveManufacturerData()) {
        std::string mdata = adv.getManufacturerData();
        if (mdata.size() >= 2) {
            uint16_t mid =
                (uint8_t)mdata[0] | ((uint16_t)(uint8_t)mdata[1] << 8);
            obj["manufacturer_id"] = mid;
        }
        obj["manufacturer_data"] = toHex(mdata);
    }

    // service_uuids
    JsonArray suArray = obj.createNestedArray("service_uuids");
    for (size_t i = 0; i < adv.getServiceUUIDCount(); ++i) {
        suArray.add(String(adv.getServiceUUID(i).toString().c_str()));
    }

    // tx_power
    if (adv.getPayload().size() > 0) {
        int8_t tx;
        size_t pos = 0;
        const uint8_t* payload = adv.getPayload().data();
        size_t length = adv.getPayload().size();
        while (pos < length) {
            if (pos + 1 > length) break;
            uint8_t adLength = payload[pos];
            if (adLength == 0 || pos + adLength >= length) break;
            uint8_t adType = payload[pos + 1];
            if (adType == 0x0A && adLength >= 2 && pos + 2 < length) {
                tx = (int8_t)payload[pos + 2];
                obj["tx_power"] = tx;
                break;
            }
            pos += adLength + 1;
        }
    }
}

void parseServerResponse(const String& response) {
    int keyIndex = response.indexOf("\"target_mac\"");
    if (keyIndex < 0) return;

    int colonIndex = response.indexOf(":", keyIndex);
    int firstQuote = response.indexOf("\"", colonIndex + 1);
    int secondQuote = response.indexOf("\"", firstQuote + 1);

    if (colonIndex >= 0 && firstQuote >= 0 && secondQuote > firstQuote) {
        String mac = response.substring(firstQuote + 1, secondQuote);
        mac.toUpperCase();
        if (mac.length() > 0) {
            targetMacAddress = mac;
            currentStatus = TRACKING_TARGET;
            notFoundCount = 0;
            // コールバックはloop内で設定するのでここでは不要

            Serial.println("Tracking target MAC set to: " + targetMacAddress);
        }
    }
}

void sendJsonToServer(const String& jsonData) {
    if (!isWiFiConnected()) {
        Serial.println("WiFi not connected. Skipping HTTP send.");
        return;
    }

    HTTPClient http;
    String url =
        String("http://") + SERVER_IP + ":" + SERVER_PORT + SERVER_ENDPOINT;

    http.begin(url);
    http.addHeader("Content-Type", "application/json");

    Serial.println("Sending to server:");
    Serial.println(jsonData);

    int httpResponseCode = http.POST(jsonData);

    if (httpResponseCode > 0) {
        Serial.printf("HTTP Response code: %d\n", httpResponseCode);
        String response = http.getString();
        Serial.println("Server response: " + response);
        parseServerResponse(response);
    } else {
        Serial.printf("HTTP POST failed, error: %s\n",
                      http.errorToString(httpResponseCode).c_str());
    }

    http.end();
}

void sendDeviceListToServer(NimBLEScanResults& results) {
    DynamicJsonDocument doc(2048);

    doc["timestamp"] = millis();

    JsonArray devices = doc.createNestedArray("devices");
    int count = results.getCount();

    for (int i = 0; i < count; i++) {
        const NimBLEAdvertisedDevice* adv = results.getDevice(i);
        JsonObject devObj = devices.createNestedObject();
        buildDeviceJson(*adv, devObj);
    }

    String jsonData;
    serializeJson(doc, jsonData);
    // Serial.printf("JSON Data to send:\n%s\n", jsonData.c_str());
    sendJsonToServer(jsonData);
}

void loop() {
    switch (currentStatus) {
        case DEVICE_SCANNING: {
            pBLEScan->setScanCallbacks(nullptr, false);
            pBLEScan->clearResults();
            pBLEScan->start(SCAN_MILLISECONDS, false);

            uint32_t elapsed = 0;
            const uint32_t wdt_feed_interval = 1000;
            while (elapsed < SCAN_MILLISECONDS) {
                uint32_t wait_time =
                    min(wdt_feed_interval, SCAN_MILLISECONDS - elapsed);
                vTaskDelay(wait_time / portTICK_PERIOD_MS);
                elapsed += wait_time;
                esp_task_wdt_reset();
            }

            pBLEScan->stop();
            vTaskDelay(100 / portTICK_PERIOD_MS);

            NimBLEScanResults results = pBLEScan->getResults();
            Serial.printf("\n--- Scan complete: %d devices found ---\n",
                          results.getCount());
            sendDeviceListToServer(results);
            Serial.println("--- End of scan ---\n");
            break;
        }
        case TRACKING_TARGET: {
            static MyAdvertisedDeviceCallbacks callbacks;
            static bool callbackSet = false;

            if (!callbackSet) {
                pBLEScan->setScanCallbacks(&callbacks, true);
                callbackSet = true;
            }

            targetFoundInCurrentScan = false;

            pBLEScan->start(SCAN_MILLISECONDS, false);
            vTaskDelay(SCAN_MILLISECONDS / portTICK_PERIOD_MS);

            if (!targetFoundInCurrentScan) {
                notFoundCount++;
                if (notFoundCount > MAX_NOT_FOUND) {
                    currentStatus = DEVICE_SCANNING;
                    targetMacAddress = "";
                    notFoundCount = 0;
                    callbackSet = false;
                    pBLEScan->stop();
                    vTaskDelay(100 / portTICK_PERIOD_MS);
                    pBLEScan->setScanCallbacks(nullptr, false);
                    pBLEScan->clearResults();

                    Serial.println("Target not found. Requesting reselect...");
                    lcd.clear();
                    lcd.setCursor(0, 0);
                    lcd.print("Target lost!");
                    lcd.setCursor(0, 1);
                    lcd.print("Reselect a device");
                    requestReselectToServer();
                    vTaskDelay(500 / portTICK_PERIOD_MS);
                }
            }
            break;
        }
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);
}

void processDataTask(void* pvParameters) {
    Serial.println("ProcessDataTask started.");
    DeviceInfo info;
    int sendCount = 0;
    int lastDisplayedRssi = 0;
    char lastDistanceText[16] = "";
    bool firstDisplay = true;

    for (;;) {
        if (xQueueReceive(deviceInfoQueue, &info, pdMS_TO_TICKS(100)) ==
            pdTRUE) {
            bool isTarget = (currentStatus == TRACKING_TARGET &&
                             targetMacAddress.equalsIgnoreCase(info.address));

            if (isTarget) {
                sendCount++;
                if (sendCount >= 5) {
                    sendCount = 0;
                    DynamicJsonDocument doc(512);
                    doc["address"] = info.address;
                    doc["rssi"] = info.rssi;
                    doc["name"] = info.name;
                    doc["manufacturer_data"] = info.manufacturer;

                    String jsonData;
                    jsonData.reserve(512);
                    serializeJson(doc, jsonData);
                    sendJsonToServer(jsonData);
                    jsonData = String();
                }

                static const float alpha = 0.3f;
                static float emaRssi = NAN;

                if (isnan(emaRssi)) {
                    emaRssi = (float)info.rssi;
                } else {
                    emaRssi = alpha * (float)info.rssi + (1 - alpha) * emaRssi;
                }

                Serial.printf("[Tracking] %s RSSI: %d EMA: %.1f\n",
                              info.address, info.rssi, emaRssi);

                const char* distanceText;
                if (emaRssi > -30) {
                    distanceText = "Very Close";
                    digitalWrite(RED_LED_PIN, HIGH);
                    digitalWrite(GREEN_LED_PIN, HIGH);
                    digitalWrite(BLUE_LED_PIN, LOW);
                } else if (emaRssi > -60) {
                    distanceText = " Close      ";
                    digitalWrite(RED_LED_PIN, HIGH);
                    digitalWrite(GREEN_LED_PIN, LOW);
                    digitalWrite(BLUE_LED_PIN, LOW);
                } else if (emaRssi > -80) {
                    distanceText = "Far        ";
                    digitalWrite(GREEN_LED_PIN, HIGH);
                    digitalWrite(RED_LED_PIN, LOW);
                    digitalWrite(BLUE_LED_PIN, LOW);
                } else {
                    distanceText = "Very Far   ";
                    digitalWrite(BLUE_LED_PIN, HIGH);
                    digitalWrite(RED_LED_PIN, LOW);
                    digitalWrite(GREEN_LED_PIN, LOW);
                }

                if (firstDisplay) {
                    lcd.clear();
                    lcd.setCursor(0, 0);
                    lcd.print("Target Found!");
                    firstDisplay = false;
                }

                if (info.rssi != lastDisplayedRssi) {
                    lcd.setCursor(0, 1);
                    char rssiStr[16];
                    snprintf(rssiStr, sizeof(rssiStr), "%d dBm ", (int)emaRssi);
                    lcd.print(rssiStr);
                    lastDisplayedRssi = info.rssi;
                }

                if (strcmp(distanceText, lastDistanceText) != 0) {
                    lcd.setCursor(8, 1);
                    lcd.print(distanceText);
                    strncpy(lastDistanceText, distanceText,
                            sizeof(lastDistanceText) - 1);
                }

                targetFoundInCurrentScan = true;
                notFoundCount = 0;

            } else if (currentStatus == DEVICE_SCANNING) {
                firstDisplay = true;
                lastDisplayedRssi = 0;
                lastDistanceText[0] = '\0';
            }
        }
        vTaskDelay(1 / portTICK_PERIOD_MS);
    }
}