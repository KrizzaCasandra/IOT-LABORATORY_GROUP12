    /*
    * ======================================================================================
    * ESP32-C3 SUPERMINI WEATHER STATION (V3) - SENSOR NODE
    * ======================================================================================
    * Every SEND_INTERVAL_SEC the node reads all sensors and delivers the reading by the
    * first path that works:
    *   1. Wi-Fi  -> Firebase RTDB directly            (primary)          "via":"wifi"
    *   2. LoRa   -> receiver, which uploads it         (backup)           "via":"lora"
    * The receiver ACKs only after Firebase accepted the reading. If both paths fail the
    * reading is dropped, but its rain tips carry over into the next reading.
    * Records go to devices/<NODE_ID> in Firebase.
    *
    * Hardware: V3 board with NO microSD module in J16 (its MISO line blocks the LoRa
    * radio). The radio is polled over SPI, so SX1276 DIO0/DIO1 are not used.
    * ======================================================================================
    */

    #include <Arduino.h>
    #include <Wire.h>
    #include <SPI.h>
    #include <WiFi.h>
    #include <WiFiClientSecure.h>
    #include <HTTPClient.h>
    #include <time.h>
    #include <sys/time.h>
    #include <assert.h>

    #include <AS5600.h>
    #include <SensirionI2cScd4x.h>
    #include <Adafruit_BMP085.h>
    #include <BH1750.h>
    #include <RadioLib.h>

    // ======================================================================================
    // USER CONFIGURATION
    // ======================================================================================

    // --- Send Interval ---
    #define SEND_INTERVAL_SEC         5      // Seconds between readings (300 = 5 min)

    // --- Wi-Fi Credentials (primary path) ---
    #define WIFI_SSID                 "YOUR_WIFI_SSID"
    #define WIFI_PASS                 "YOUR_WIFI_PASSWORD"
    #define WIFI_CONNECT_TIMEOUT_MS   10000

    // --- Firebase RTDB (database secret auth) - same values as the receiver ---
    #define FIREBASE_DB_URL           "YOUR_FIREBASE_DATABASE_URL/"
    #define FIREBASE_DB_TOKEN         "YOUR_FIREBASE_DATABASE_SECRET"
    #define NODE_ID                   "G1&12"     // this sender's node name (sent in every packet)
    #define NODE_ID_URL               "G1%2612"   // same name for URLs: '&' is written %26
    #define DB_URL                    FIREBASE_DB_URL "devices/" NODE_ID_URL ".json?auth=" FIREBASE_DB_TOKEN
    #define HTTP_TIMEOUT_MS           8000

    // --- NTP Time Sync (GMT+8 Philippines) ---
    #define NTP_SERVER                "pool.ntp.org"
    #define GMT_OFFSET_SEC            28800   // GMT+8
    #define DAYLIGHT_OFFSET_SEC       0

    // --- LoRa Backup ---
    #define ACK_TIMEOUT_MS            20000   // Receiver ACKs after its Firebase upload (~1-3 s, max ~16 s)

    // --- LoRa RF Parameters (SX1276) - MUST MATCH THE RECEIVER EXACTLY ---
    #define LORA_FREQ_MHZ             923.0f  // 923.0 MHz (AS923 PH) or 915.0 MHz
    #define LORA_BW_KHZ               125.0f
    #define LORA_SF                   9
    #define LORA_CR                   7
    #define LORA_SYNC_WORD            0x12
    #define LORA_TX_POWER_DBM         17

    // ======================================================================================
    // V3 HARDWARE PIN DEFINITIONS
    // ======================================================================================
    #define PM25_VO_PIN               0       // GPIO0: Analog input via 10k/20k divider
    #define PM25_LED_PIN              1       // GPIO1: 2N7000 Gate (Active HIGH)
    #define WIND_SPEED_PIN            2       // GPIO2: LM393 wind speed sensor DO
    #define RAIN_GAUGE_PIN            3       // GPIO3: Hall effect rain gauge DO

    #define SPI_MISO_PIN              4       // GPIO4: SX1276 MISO
    #define SPI_MOSI_PIN              5       // GPIO5: SX1276 MOSI
    #define SPI_SCK_PIN               6       // GPIO6: SX1276 SCK
    #define LORA_NSS_PIN              7       // GPIO7: SX1276 NSS / CS
    #define LORA_RST_PIN              8       // GPIO8: SX1276 REST + 10k pull-up R8

    #define I2C_SCL_PIN               9       // GPIO9: Shared I2C SCL
    #define I2C_SDA_PIN               10      // GPIO10: Shared I2C SDA

    // ======================================================================================
    // HARDWARE & NETWORK OBJECTS
    // ======================================================================================
    AS5600 as5600;
    SensirionI2cScd4x scd4x;
    Adafruit_BMP085 bmp;
    BH1750 lightMeter;
    SX1276 radio = new Module(LORA_NSS_PIN, RADIOLIB_NC, LORA_RST_PIN, RADIOLIB_NC, SPI);

    WiFiClientSecure secureClient;
    HTTPClient http;

    // Rain gauge calibration & ISR state
    const float MM_PER_PULSE = 0.173f;
    volatile unsigned long rainTipCount = 0;
    volatile unsigned long lastRainTipMicros = 0;
    volatile int lastRainLevel = HIGH;

    // Wind speed calibration & ISR state (1 Hz = 2.4 km/h = 0.6667 m/s)
    const float WIND_MS_PER_HZ = 2.4f / 3.6f;
    volatile unsigned long windPulseCount = 0;
    volatile unsigned long lastWindPulseMicros = 0;

    // Sharp GP2Y1014AU0F PM2.5 constants (10k / 20k voltage divider -> 1.5x)
    const float PM25_DIVIDER_RATIO = (10.0f + 20.0f) / 20.0f;
    // Clean-air output (Voc) differs per sensor (typ. 0.6-0.9 V), so like Sharp's app note the
    // baseline starts at the 1.5 V max and follows the lowest Vo seen.
    // shortcut: baseline resets on reboot (boot air counts as clean until cleaner air is seen); save it in NVS if that matters
    const float PM25_VOC_MAX = 1.50f;
    float pm25Voc = PM25_VOC_MAX;

    // Sensor & radio state
    bool bmpConnected = false;
    bool bh1750Connected = false;
    bool loraReady = false;

    uint16_t latestCo2 = 0;
    float latestScdTemp = NAN;
    float latestScdHum = NAN;
    float latestWindDeg = NAN;

    // Reading IDs: (bootId << 16) | seqNo, matched against the receiver's ACK. bootId is
    // random per power-up so a late ACK from before a reboot can't match a new reading.
    uint16_t bootId = 0;
    uint16_t seqNo = 0;

    // Timing trackers
    unsigned long lastScdCheckMs = 0;
    unsigned long lastSendMs = 0;
    unsigned long lastWindResetMs = 0;

    // ======================================================================================
    // INTERRUPT SERVICE ROUTINES (C++20-SAFE VOLATILE WRITES)
    // ======================================================================================
    // The magnet faces the sensor in one bucket position and not the other, so every state
    // change (HIGH->LOW or LOW->HIGH) is one tip, as in the original Instructables gauge.
    void IRAM_ATTR onRainTip() {
      int level = digitalRead(RAIN_GAUGE_PIN);
      unsigned long now = micros();
      if (level != lastRainLevel && now - lastRainTipMicros > 100000) {  // 100 ms debounce
        rainTipCount = rainTipCount + 1;
        lastRainTipMicros = now;
        lastRainLevel = level;
      }
    }

    void IRAM_ATTR onWindPulse() {
      unsigned long now = micros();
      if (now - lastWindPulseMicros > 5000) { // 5 ms debounce
        windPulseCount = windPulseCount + 1;
        lastWindPulseMicros = now;
      }
    }

    // ======================================================================================
    // FLAGS PLACEHOLDER (LEFT BLANK FOR NOW)
    // ======================================================================================
    int computeFlags() {
      int flags = 0;

      // TODO: Leave blank for now - add fault/status bitmask logic here later

      return flags;
    }

    // ======================================================================================
    // CLOCK (NTP OVER WI-FI, OR THE RECEIVER'S ACK WHEN ONLY LORA WORKS)
    // ======================================================================================
    bool clockIsSet() {
      return time(nullptr) >= 946684800;  // >= year 2000
    }

    void setSystemTime(time_t timestamp) {
      struct timeval tv;
      tv.tv_sec = timestamp;
      tv.tv_usec = 0;
      settimeofday(&tv, NULL);
    }

    // ======================================================================================
    // WI-FI, TIME SYNC & FIREBASE RTDB HTTP POST
    // ======================================================================================
    bool connectWiFi() {
      if (WiFi.status() == WL_CONNECTED) return true;

      WiFi.mode(WIFI_STA);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      Serial.print("Connecting to WiFi");

      unsigned long startMs = millis();
      while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < WIFI_CONNECT_TIMEOUT_MS) {
        delay(500);
        Serial.print(".");
      }
      Serial.println();

      if (WiFi.status() == WL_CONNECTED) {
        Serial.print("WiFi Connected! IP: ");
        Serial.println(WiFi.localIP());
        return true;
      }

      Serial.println("WiFi Connection Timed Out.");
      return false;
    }

    bool syncNTPTime(int timeoutSec = 10) {
      configTime(GMT_OFFSET_SEC, DAYLIGHT_OFFSET_SEC, NTP_SERVER);
      struct tm timeinfo;
      int count = 0;
      while (!getLocalTime(&timeinfo) && count < (timeoutSec * 2)) {
        delay(500);
        Serial.print(".");
        count++;
      }
      Serial.println();
      return getLocalTime(&timeinfo);
    }

    // Fetches the latest entry's epoch timestamp from Firebase RTDB (NTP fallback only)
    time_t getLastDatabaseTimestamp() {
      if (WiFi.status() != WL_CONNECTED) return 0;

      String queryUrl = String(DB_URL);
      queryUrl += (queryUrl.indexOf('?') >= 0) ? "&" : "?";
      queryUrl += "orderBy=\"$key\"&limitToLast=1";

      http.begin(secureClient, queryUrl);
      int httpStatus = http.GET();
      time_t lastTimestamp = 0;

      if (httpStatus >= 200 && httpStatus < 300) {
        String payload = http.getString();
        int tsIdx = payload.indexOf("\"ts\":");
        if (tsIdx >= 0) {
          lastTimestamp = strtoll(payload.c_str() + tsIdx + 5, NULL, 10);
        }
      } else {
        Serial.printf("DB timestamp fetch failed (HTTP %d)\n", httpStatus);
      }

      http.end();
      return lastTimestamp;
    }

    void ensureTimeSynced() {
      if (clockIsSet() || WiFi.status() != WL_CONNECTED) return;

      Serial.println("Syncing time with NTP...");
      if (syncNTPTime(10)) {
        Serial.println("Time successfully synced via NTP!");
      } else {
        Serial.println("NTP timed out. Trying DB timestamp recovery...");
        time_t lastDbTs = getLastDatabaseTimestamp();
        if (lastDbTs > 0) {
          setSystemTime(lastDbTs);
          Serial.printf("System clock recovered from DB: %ld\n", (long)lastDbTs);
        } else {
          Serial.println("Time recovery failed; this reading goes by LoRa.");
        }
      }
    }

    bool sendHttpPost(const String& jsonPayload) {
      if (WiFi.status() != WL_CONNECTED) return false;

      http.begin(secureClient, DB_URL);
      http.addHeader("Content-Type", "application/json");

      int httpStatus = http.POST(jsonPayload);
      bool ok = (httpStatus >= 200 && httpStatus < 300);

      if (ok) {
        Serial.printf("[HTTP POST] Success (HTTP %d)\n", httpStatus);
      } else {
        Serial.printf("[HTTP POST] Failed (HTTP %d): %s\n", httpStatus, http.errorToString(httpStatus).c_str());
      }

      http.end();
      return ok;
    }

    // Base reading + link fields: same record shape the receiver writes for LoRa readings
    bool uploadViaWifi(const String& base) {
      if (WiFi.status() != WL_CONNECTED || base.indexOf("\"ts\":") < 0) return false;

      char tail[64];
      snprintf(tail, sizeof(tail), ",\"rssi\":%d,\"snr\":0.0,\"via\":\"wifi\"}", (int)WiFi.RSSI());
      return sendHttpPost(base.substring(0, base.length() - 1) + tail);
    }

    // ======================================================================================
    // SENSOR HELPERS
    // ======================================================================================
    float readPm25Voltage(int samples = 5) {
      float totalVo = 0.0f;

      for (int i = 0; i < samples; i++) {
        digitalWrite(PM25_LED_PIN, HIGH);
        delayMicroseconds(280);

        uint32_t adcMv = analogReadMilliVolts(PM25_VO_PIN);
        float vo = (adcMv / 1000.0f) * PM25_DIVIDER_RATIO;
        totalVo += vo;

        delayMicroseconds(5);
        digitalWrite(PM25_LED_PIN, LOW);
        delayMicroseconds(9680);
      }

      return totalVo / samples;
    }

    float readPm25UgM3(int samples = 5) {
      float avgVo = readPm25Voltage(samples);
      if (avgVo > 0.10f && avgVo < pm25Voc) pm25Voc = avgVo;  // < 0.1 V = sensor unpowered/miswired, not clean air
      Serial.printf("[PM2.5] Vo = %.3f V, clean-air baseline = %.3f V\n", avgVo, pm25Voc);
      float dustDensityMgM3 = 0.17f * (avgVo - pm25Voc);
      if (dustDensityMgM3 < 0.0f) {
        dustDensityMgM3 = 0.0f;
      }
      return dustDensityMgM3 * 1000.0f;
    }

    void pollScd40() {
      if (millis() - lastScdCheckMs < 500) return;
      lastScdCheckMs = millis();

      bool dataReady = false;
      if (scd4x.getDataReadyStatus(dataReady) == 0 && dataReady) {
        uint16_t co2 = 0;
        float temp = 0.0f, hum = 0.0f;

        if (scd4x.readMeasurement(co2, temp, hum) == 0) {
          if (co2 > 0) {
            latestCo2 = co2;
          }
          latestScdTemp = temp;
          latestScdHum = hum;
        }
      }
    }

    // ======================================================================================
    // LORA INIT, TRANSMIT & ACK (BACKUP PATH)
    // ======================================================================================

    // DIO0 and DIO1 may be tied together on the V3 board. Mapping DIO0 to CadDone (CAD is
    // never used) keeps both pins LOW, so they never fight. Run after every start*().
    void quietDioPins() {
      radio.setDIOMapping(0, RADIOLIB_SX127X_DIO0_LORA_CAD_DONE);
    }

    bool initLoRa() {
      pinMode(LORA_NSS_PIN, OUTPUT);
      digitalWrite(LORA_NSS_PIN, HIGH);
      SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);

      int state = radio.begin(
        LORA_FREQ_MHZ,
        LORA_BW_KHZ,
        LORA_SF,
        LORA_CR,
        LORA_SYNC_WORD,
        LORA_TX_POWER_DBM
      );

      if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] SX1276 init failed, code: %d\n", state);
        if (state == RADIOLIB_ERR_CHIP_NOT_FOUND) {
          Serial.println("[LoRa] Chip not found: check SPI wiring, NSS, 3V3, and that no microSD module is in J16.");
        }
        return false;
      }

      radio.setCRC(true);
      quietDioPins();
      Serial.printf("[LoRa] SX1276 initialized at %.1f MHz (SF%d)\n", LORA_FREQ_MHZ, LORA_SF);
      return true;
    }

    // Sends one packet and waits for TxDone by polling the radio over SPI
    bool loraTransmit(const char* msg) {
      if (!loraReady) return false;

      int state = radio.startTransmit(msg);
      if (state != RADIOLIB_ERR_NONE) {
        Serial.printf("[LoRa] Transmit failed to start, code: %d\n", state);
        return false;
      }
      quietDioPins();

      unsigned long timeoutMs = radio.getTimeOnAir(strlen(msg)) / 1000UL + 1000UL;
      unsigned long startMs = millis();
      bool done = false;
      while (millis() - startMs < timeoutMs) {
        if (radio.getIRQFlags() & RADIOLIB_SX127X_CLEAR_IRQ_FLAG_TX_DONE) {
          done = true;
          break;
        }
        delay(5);
      }
      radio.finishTransmit();

      if (!done) Serial.println("[LoRa] Transmit timed out (no TxDone).");
      return done;
    }

    // Receiver reply format: "ACK,<id>,<epoch>" (epoch 0 = receiver clock not set yet)
    bool parseAck(const String& s, uint32_t expectId, time_t& epoch) {
      if (!s.startsWith("ACK,")) return false;
      char* end = NULL;
      unsigned long id = strtoul(s.c_str() + 4, &end, 10);
      if (end == NULL || *end != ',' || id != expectId) return false;
      epoch = (time_t)strtoll(end + 1, NULL, 10);
      return true;
    }

    // Sends a reading and listens for the receiver's ACK. true = it is in Firebase.
    bool sendWithAck(const String& json, uint32_t id) {
      if (!loraTransmit(json.c_str())) return false;

      radio.startReceive();
      quietDioPins();
      unsigned long startMs = millis();
      while (millis() - startMs < ACK_TIMEOUT_MS) {
        if (radio.getIRQFlags() & RADIOLIB_SX127X_CLEAR_IRQ_FLAG_RX_DONE) {
          String reply;
          time_t epoch = 0;
          if (radio.readData(reply) == RADIOLIB_ERR_NONE && parseAck(reply, id, epoch)) {
            radio.standby();
            if (!clockIsSet() && epoch >= 946684800) setSystemTime(epoch);
            return true;
          }
        }
        delay(5);
      }
      radio.standby();
      return false;
    }

    // ======================================================================================
    // COMPACT JSON PAYLOAD BUILDER (NO ARDUINOJSON OVERHEAD)
    // "tempC" must stay the first key: the receiver uses it to recognise our packets.
    // "ts" is included once the clock is set; "rssi"/"snr"/"via" are added on delivery.
    // ======================================================================================
    void fmtNum(char* out, size_t len, float val, int decimals) {
      if (isnan(val) || isinf(val)) {
        strncpy(out, "null", len);
        out[len - 1] = '\0';
      } else {
        snprintf(out, len, "%.*f", decimals, val);
      }
    }

    String buildJsonPayload(
      float tempC,
      float humPct,
      float presHpa,
      uint16_t co2,
      float pm25,
      float windMs,
      float windDeg,
      float rainMm,
      float lux,
      float batV,
      int flags,
      uint32_t id
    ) {
      char sTemp[12], sHum[12], sPres[12], sPm[12], sWindMs[12];
      char sWindDeg[12], sRain[12], sLux[12], sBat[12];
      char sTs[24] = "";

      fmtNum(sTemp, sizeof(sTemp), tempC, 1);
      fmtNum(sHum, sizeof(sHum), humPct, 1);
      fmtNum(sPres, sizeof(sPres), presHpa, 1);
      fmtNum(sPm, sizeof(sPm), pm25, 1);
      fmtNum(sWindMs, sizeof(sWindMs), windMs, 1);
      fmtNum(sRain, sizeof(sRain), rainMm, 1);
      fmtNum(sLux, sizeof(sLux), lux, 1);
      fmtNum(sBat, sizeof(sBat), batV, 2);

      if (isnan(windDeg) || isinf(windDeg)) {
        strcpy(sWindDeg, "null");
      } else {
        snprintf(sWindDeg, sizeof(sWindDeg), "%d", (int)roundf(windDeg));
      }

      if (clockIsSet()) {
        snprintf(sTs, sizeof(sTs), ",\"ts\":%ld", (long)time(nullptr));
      }

      char buf[256];  // LoRa max payload is 255 bytes
      snprintf(
        buf, sizeof(buf),
        "{\"tempC\":%s,\"humPct\":%s,\"presHpa\":%s,\"co2\":%u,"
        "\"pm25\":%s,\"windMs\":%s,\"windDeg\":%s,\"rainMm\":%s,\"lux\":%s,"
        "\"batV\":%s,\"flags\":%d,\"id\":%lu,\"node\":\"" NODE_ID "\"%s}",
        sTemp, sHum, sPres, co2,
        sPm, sWindMs, sWindDeg, sRain, sLux,
        sBat, flags, (unsigned long)id, sTs
      );

      return String(buf);
    }

    // ======================================================================================
    // SENSOR SAMPLING & DELIVERY CYCLE
    // ======================================================================================
    void performSendCycle() {
      pollScd40();

      if (!loraReady) {
        loraReady = initLoRa();
      }
      if (connectWiFi()) {
        ensureTimeSynced();
      }

      unsigned long nowMs = millis();
      float windElapsedSec = (nowMs - lastWindResetMs) / 1000.0f;
      lastWindResetMs = nowMs;

      noInterrupts();
      unsigned long intervalRainTips = rainTipCount;
      unsigned long intervalWindPulses = windPulseCount;
      windPulseCount = 0;
      interrupts();

      float rainMm = intervalRainTips * MM_PER_PULSE;
      float windHz = (windElapsedSec > 0.0f) ? ((float)intervalWindPulses / windElapsedSec) : 0.0f;
      float windMs = windHz * WIND_MS_PER_HZ;
      Serial.printf("[Wind] %lu pulses in %.0f s = %.2f Hz -> %.1f m/s\n",
                    intervalWindPulses, windElapsedSec, windHz, windMs);

      if (as5600.isConnected() && as5600.magnetDetected()) {
        latestWindDeg = as5600.rawAngle() * AS5600_RAW_TO_DEGREES;
      } else {
        latestWindDeg = NAN;
      }

      float bmpTemp = NAN;
      float presHpa = NAN;
      if (bmpConnected) {
        bmpTemp = bmp.readTemperature();
        presHpa = bmp.readPressure() / 100.0f;
      }

      float lux = NAN;
      if (bh1750Connected) {
        float reading = lightMeter.readLightLevel();
        if (reading >= 0.0f) {
          lux = reading;
        }
      }

      float pm25 = readPm25UgM3(5);
      float tempC = !isnan(latestScdTemp) ? latestScdTemp : bmpTemp;
      float humPct = latestScdHum;
      float batV = 0.00f;
      int flags = computeFlags();

      seqNo++;
      if (seqNo == 0) seqNo = 1;
      uint32_t id = ((uint32_t)bootId << 16) | seqNo;

      String payload = buildJsonPayload(
        tempC, humPct, presHpa, latestCo2, pm25,
        windMs, latestWindDeg, rainMm, lux, batV, flags, id
      );

      Serial.println("\n--- SEND CYCLE ---");
      Serial.println("Payload: " + payload);

      // 1. Wi-Fi straight to Firebase  2. LoRa backup via the receiver
      bool viaWifi = uploadViaWifi(payload);
      bool delivered = viaWifi;
      // LoRa: random 0-2 s delay, one retry, so two senders transmitting together both get through
      for (int attempt = 0; !delivered && attempt < 2; attempt++) {
        delay(random(0, 2000));
        delivered = sendWithAck(payload, id);
      }

      // Rain tips are only cleared once the reading is in Firebase
      if (delivered) {
        Serial.printf("[Path] Delivered via %s.\n", viaWifi ? "Wi-Fi" : "LoRa backup");
        noInterrupts();
        rainTipCount = rainTipCount - intervalRainTips;
        interrupts();
      } else {
        Serial.println("[Path] Wi-Fi and LoRa both failed -> reading dropped; rain tips kept for the next one.");
      }
    }

    // ======================================================================================
    // STARTUP SELF-TESTS
    // ======================================================================================
    void runSensorSelfTests() {
      Serial.println("\n=== WEATHER STATION V3 - SENSOR SELF-TEST ===");

      float pmVo = readPm25Voltage(5);
      if (pmVo > 0.10f && pmVo < 3.60f) {
        Serial.printf(" GP2Y1014AU0F (PM2.5): Vo = %.2f V (Est. %.1f ug/m3)\n", pmVo, readPm25UgM3(3));
      } else {
        Serial.printf(" GP2Y1014AU0F (PM2.5): Abnormal Vo = %.2f V (Check 5V power/wiring)\n", pmVo);
      }

      if (digitalRead(RAIN_GAUGE_PIN) == HIGH) {
        Serial.println(" Rain Gauge (GPIO3): HIGH (bucket on the side away from the magnet)");
      } else {
        Serial.println(" Rain Gauge (GPIO3): LOW (bucket on the magnet side) - both are normal");
      }

      Serial.printf(" Wind Speed (GPIO2): Current state = %s\n",
                    digitalRead(WIND_SPEED_PIN) == HIGH ? "HIGH" : "LOW");

      if (as5600.isConnected()) {
        if (as5600.magnetDetected()) {
          float deg = as5600.rawAngle() * AS5600_RAW_TO_DEGREES;
          Serial.printf(" AS5600 (Wind Vane): Connected & Magnet OK (Angle: %.2f deg)\n", deg);
        } else {
          Serial.println(" AS5600 (Wind Vane): I2C OK, but NO magnet detected!");
        }
      } else {
        Serial.println(" AS5600 (Wind Vane): Not found on I2C bus!");
      }

      if (bmpConnected) {
        float t = bmp.readTemperature();
        float p = bmp.readPressure() / 100.0f;
        if (p > 300.0f && p < 1100.0f) {
          Serial.printf(" BMP180 (Barometer): %.1f C, %.2f hPa\n", t, p);
        } else {
          Serial.printf(" BMP180 (Barometer): Connected, unusual pressure (%.2f hPa)\n", p);
        }
      } else {
        Serial.println(" BMP180 (Barometer): Not found on I2C bus!");
      }

      if (bh1750Connected) {
        delay(180);
        float lux = lightMeter.readLightLevel();
        if (lux >= 0.0f) {
          Serial.printf(" BH1750 (Light): %.1f lux\n", lux);
        } else {
          Serial.println(" BH1750 (Light): Invalid reading (< 0 lux)");
        }
      } else {
        Serial.println(" BH1750 (Light): Not found on I2C bus!");
      }

      uint64_t serialNumber = 0;
      uint16_t scdErr = scd4x.getSerialNumber(serialNumber);
      if (scdErr == 0) {
        Serial.printf(" SCD40 (CO2/Temp/RH): Connected (Serial: 0x%llX)\n", serialNumber);
      } else {
        Serial.printf(" SCD40 (CO2/Temp/RH): I2C Error %u\n", scdErr);
      }

      Serial.println("===================================================\n");
    }

    // ======================================================================================
    // SETUP
    // ======================================================================================
    void setup() {
      Serial.begin(115200);
      delay(2000);

      bootId = (uint16_t)(esp_random() % 65535UL + 1UL);

      // Parser self-checks (cheap; catch edits that break the link protocol)
      time_t t = 0;
      assert(parseAck("ACK,65537,1765000000", 65537, t) && t == 1765000000);
      assert(!parseAck("ACK,65538,1765000000", 65537, t));

      secureClient.setInsecure();
      http.setConnectTimeout(HTTP_TIMEOUT_MS);
      http.setTimeout(HTTP_TIMEOUT_MS);

      // Keep the radio deselected until it is set up
      pinMode(LORA_NSS_PIN, OUTPUT);
      digitalWrite(LORA_NSS_PIN, HIGH);

      pinMode(PM25_LED_PIN, OUTPUT);
      digitalWrite(PM25_LED_PIN, LOW);
      analogReadResolution(12);
      analogSetAttenuation(ADC_11db);

      pinMode(RAIN_GAUGE_PIN, INPUT_PULLUP);
      lastRainLevel = digitalRead(RAIN_GAUGE_PIN);  // either rest position is normal
      attachInterrupt(digitalPinToInterrupt(RAIN_GAUGE_PIN), onRainTip, CHANGE);

      pinMode(WIND_SPEED_PIN, INPUT_PULLUP);
      attachInterrupt(digitalPinToInterrupt(WIND_SPEED_PIN), onWindPulse, FALLING);

      Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
      Wire.setClock(100000);
      Wire.setTimeOut(500);

      as5600.begin();
      bmpConnected = bmp.begin();
      bh1750Connected = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);

      scd4x.begin(Wire, SCD40_I2C_ADDR_62);
      scd4x.stopPeriodicMeasurement();
      delay(500);

      runSensorSelfTests();

      scd4x.setTemperatureOffset(4.0f);
      delay(10);
      scd4x.startPeriodicMeasurement();
      unsigned long scdStartMs = millis();

      loraReady = initLoRa();  // also starts the SPI bus

      noInterrupts();
      windPulseCount = 0;
      interrupts();
      lastWindResetMs = millis();

      // Wait (max 5.5 s) for the first SCD40 reading so reading #1 has CO2 in it
      while (latestCo2 == 0 && (millis() - scdStartMs) < 5500UL) {
        pollScd40();
        delay(100);
      }

      lastSendMs = millis();
      performSendCycle();
      Serial.printf("Next reading in %d seconds.\n", SEND_INTERVAL_SEC);
    }

    // ======================================================================================
    // MAIN LOOP (REGULAR MILLIS INTERVAL)
    // ======================================================================================
    void loop() {
      pollScd40();

      unsigned long nowMs = millis();
      if ((nowMs - lastSendMs) < ((unsigned long)SEND_INTERVAL_SEC * 1000UL)) {
        delay(50);
        return;
      }

      lastSendMs = nowMs;
      performSendCycle();
    }
