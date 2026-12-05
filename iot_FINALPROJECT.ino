#include <Arduino.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <Adafruit_BMP085.h>
#include <Adafruit_LTR390.h>
#include <AS5600.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <time.h>

// =====================================================
// WIFI + FIREBASE
// TYPE YOUR OWN CREDENTIALS
// =====================================================

const char* WIFI_NAME =
    "ADAMTHIRD DECO";

const char* WIFI_PASSWORD =
    "P@ssword1118";

const char* FIREBASE_API_KEY =
    "AIzaSyBf5X_MCghsqD3W7Cj7nwC1wqMc6FE3mUU";

const char* DEVICE_EMAIL =
    "eliza.marie.puno@adamson.edu.ph";

const char* DEVICE_PASSWORD =
    "123456";

const char* DATABASE_URL =
    "https://iotlabproject-a9b08-default-rtdb.asia-southeast1.firebasedatabase.app/";


constexpr uint8_t SCD40_ADDRESS = 0x62;

// Rain Hall sensor
constexpr uint8_t HALL_PIN = 6;

// LM393 wind sensor
constexpr uint8_t WIND_PIN = 7;

// GP2Y dust sensor
constexpr uint8_t DUST_ADC_PIN = 0;
constexpr uint8_t DUST_LED_PIN = 3;

// Current hardware settings
constexpr bool ENABLE_DUST_SAMPLING = true;

// Keep false until the final wind mechanism
// is fully verified/calibrated.
constexpr bool WIND_VERIFIED = false;

// Firebase upload every 30 seconds
constexpr uint32_t UPLOAD_INTERVAL_MS = 30000;

// Sign in again before token expires
constexpr uint32_t TOKEN_RENEW_MS =
    45UL * 60UL * 1000UL;


// =====================================================
// SENSOR SNAPSHOT
// =====================================================

struct Snapshot {
  bool scdOk;
  bool pressureOk;
  bool lightOk;
  bool vaneOk;
  bool windHigh;

  uint16_t co2Ppm;

  uint32_t lightRaw;
  uint32_t rainTips;
  uint32_t windPulses;
  uint32_t windChanges;

  float temperatureC;
  float humidityPct;
  float pressureHpa;
  float vaneDeg;
  float windHz;
  float dustRaw;
};


// =====================================================
// FUNCTION DECLARATIONS
// =====================================================

void weatherJson(
    JsonDocument& doc,
    const Snapshot& sample
);

Snapshot readSensors();


// =====================================================
// SENSOR OBJECTS
// =====================================================

Adafruit_BMP085 bmp180;
Adafruit_LTR390 ltr390;
AS5600 vane;

bool scdRunning = false;
bool bmpReady = false;
bool ltrReady = false;
bool vaneReady = false;


// =====================================================
// FREERTOS / PULSE COUNTERS
// =====================================================

QueueHandle_t latestSample = nullptr;

portMUX_TYPE pulseLock =
    portMUX_INITIALIZER_UNLOCKED;

volatile uint32_t rainTips = 0;
volatile uint32_t windPulses = 0;
volatile uint32_t windChanges = 0;

uint32_t previousWindPulses = 0;
uint32_t previousWindMs = 0;


// =====================================================
// RAIN INTERRUPT
// =====================================================

void IRAM_ATTR onRainPulse() {

  static uint32_t lastTipMs = 0;

  const uint32_t now = millis();

  // 75 ms debounce
  if (now - lastTipMs < 75) {
    return;
  }

  lastTipMs = now;

  portENTER_CRITICAL_ISR(&pulseLock);

  rainTips++;

  portEXIT_CRITICAL_ISR(&pulseLock);
}


// =====================================================
// WIND INTERRUPT
// =====================================================

void IRAM_ATTR onWindChange() {

  portENTER_CRITICAL_ISR(&pulseLock);

  windChanges++;

  // One insertion + removal = one full pulse
  if (windChanges % 2 == 0) {
    windPulses++;
  }

  portEXIT_CRITICAL_ISR(&pulseLock);
}


// =====================================================
// SCD40 COMMAND
// =====================================================

bool sendScdCommand(uint16_t command) {

  Wire.beginTransmission(SCD40_ADDRESS);

  Wire.write(
      static_cast<uint8_t>(
          command >> 8
      )
  );

  Wire.write(
      static_cast<uint8_t>(
          command
      )
  );

  return Wire.endTransmission() == 0;
}


// =====================================================
// SCD40 CRC CHECKSUM
// =====================================================

uint8_t scdChecksum(const uint8_t* data) {

  uint8_t crc = 0xFF;

  for (int i = 0; i < 2; i++) {

    crc ^= data[i];

    for (int bit = 0; bit < 8; bit++) {

      const bool highBit =
          crc & 0x80;

      crc <<= 1;

      if (highBit) {
        crc ^= 0x31;
      }
    }
  }

  return crc;
}


// =====================================================
// READ SCD40
// =====================================================

bool readScd(uint16_t* words) {

  if (
      !scdRunning ||
      !sendScdCommand(0xEC05)
  ) {
    return false;
  }

  delay(10);

  uint8_t reply[9];

  if (
      Wire.requestFrom(
          SCD40_ADDRESS,
          sizeof(reply)
      ) != sizeof(reply)
  ) {
    return false;
  }

  for (
      size_t i = 0;
      i < sizeof(reply);
      i++
  ) {

    reply[i] =
        static_cast<uint8_t>(
            Wire.read()
        );
  }

  for (int i = 0; i < 3; i++) {

    const uint8_t* word =
        reply + 3 * i;

    if (
        scdChecksum(word) !=
        word[2]
    ) {
      return false;
    }

    words[i] =
        (
            static_cast<uint16_t>(
                word[0]
            ) << 8
        ) |
        word[1];
  }

  return true;
}


// =====================================================
// DUST SENSOR
// =====================================================

float sampleDust() {

  constexpr uint16_t sampleCount = 700;

  uint32_t sum = 0;

  for (
      uint16_t i = 0;
      i < sampleCount;
      i++
  ) {

    const uint32_t start = micros();

    // IR LED ON
    digitalWrite(
        DUST_LED_PIN,
        HIGH
    );

    delayMicroseconds(280);

    sum += analogRead(
        DUST_ADC_PIN
    );

    const uint32_t pulseUs =
        micros() - start;

    if (pulseUs < 320) {

      delayMicroseconds(
          320 - pulseUs
      );
    }

    // IR LED OFF
    digitalWrite(
        DUST_LED_PIN,
        LOW
    );

    delay(9);

    const uint32_t cycleUs =
        micros() - start;

    if (cycleUs < 10000) {

      delayMicroseconds(
          10000 - cycleUs
      );
    }
  }

  return
      static_cast<float>(sum) /
      sampleCount;
}


// =====================================================
// START SENSORS
// =====================================================

void startSensors() {

  // SDA = GPIO4
  // SCL = GPIO5
  // 100 kHz I2C
  if (
      !Wire.begin(
          4,
          5,
          100000
      )
  ) {

    Serial.println(
        "Could not start I2C."
    );

    return;
  }

  // BMP180
  bmpReady =
      bmp180.begin();

  Serial.println(
      bmpReady
          ? "BMP180 ready."
          : "BMP180 not detected."
  );

  // LTR390
  ltrReady =
      ltr390.begin();

  if (ltrReady) {

    ltr390.setMode(
        LTR390_MODE_ALS
    );

    Serial.println(
        "LTR390 ready."
    );

  } else {

    Serial.println(
        "LTR390 not detected."
    );
  }

  // AS5600
  vaneReady =
      vane.begin();

  Serial.println(
      vaneReady
          ? "AS5600 ready."
          : "AS5600 not detected."
  );

  // SCD40
  // Stop previous measurement if active
  if (
      sendScdCommand(0x3F86)
  ) {

    delay(550);

    scdRunning =
        sendScdCommand(
            0x21B1
        );
  }

  Serial.println(
      scdRunning
          ? "SCD40 started."
          : "SCD40 failed to start."
  );
}


// =====================================================
// READ ALL SENSORS
// =====================================================

Snapshot readSensors() {

  Snapshot sample = {};

  // ---------------------------------
  // Dust
  // ---------------------------------

  if (ENABLE_DUST_SAMPLING) {

    sample.dustRaw =
        sampleDust();

  } else {

    delay(7000);
  }


  // ---------------------------------
  // SCD40
  // ---------------------------------

  uint16_t words[3];

  sample.scdOk =
      readScd(words);

  if (sample.scdOk) {

    sample.co2Ppm =
        words[0];

    sample.temperatureC =
        -45.0f +
        175.0f *
        words[1] /
        65535.0f;

    sample.humidityPct =
        100.0f *
        words[2] /
        65535.0f;
  }


  // ---------------------------------
  // BMP180
  // ---------------------------------

  if (bmpReady) {

    Wire.beginTransmission(
        0x77
    );

    if (
        Wire.endTransmission() == 0
    ) {

      const int32_t pressurePa =
          bmp180.readPressure();

      sample.pressureOk =
          pressurePa > 0;

      sample.pressureHpa =
          pressurePa /
          100.0f;
    }
  }


  // ---------------------------------
  // LTR390
  // ---------------------------------

  sample.lightOk =
      ltrReady &&
      ltr390.newDataAvailable();

  if (sample.lightOk) {

    sample.lightRaw =
        ltr390.readALS();
  }


  // ---------------------------------
  // AS5600
  // ---------------------------------

  sample.vaneOk =
      vaneReady &&
      vane.magnetDetected();

  if (sample.vaneOk) {

    sample.vaneDeg =
        vane.rawAngle() *
        (
            360.0f /
            4096.0f
        );
  }


  // ---------------------------------
  // Rain + Wind counters
  // ---------------------------------

  portENTER_CRITICAL(
      &pulseLock
  );

  sample.rainTips =
      rainTips;

  sample.windPulses =
      windPulses;

  sample.windChanges =
      windChanges;

  portEXIT_CRITICAL(
      &pulseLock
  );


  sample.windHigh =
      digitalRead(
          WIND_PIN
      ) == HIGH;


  // ---------------------------------
  // Wind pulse frequency
  // ---------------------------------

  const uint32_t now =
      millis();

  const uint32_t elapsedMs =
      now -
      previousWindMs;

  if (elapsedMs > 0) {

    sample.windHz =
        (
            sample.windPulses -
            previousWindPulses
        ) *
        1000.0f /
        elapsedMs;
  }

  previousWindPulses =
      sample.windPulses;

  previousWindMs =
      now;


  return sample;
}


// =====================================================
// BUILD JSON
// =====================================================

void weatherJson(
    JsonDocument& doc,
    const Snapshot& sample
) {

  if (sample.scdOk) {

    doc["temperature_c"] =
        sample.temperatureC;

    doc["humidity_pct"] =
        sample.humidityPct;

    doc["co2_ppm"] =
        sample.co2Ppm;
  }

  if (sample.pressureOk) {

    doc["station_pressure_hpa"] =
        sample.pressureHpa;
  }

  if (sample.lightOk) {

    doc["ambient_light_raw"] =
        sample.lightRaw;
  }

  if (sample.vaneOk) {

    doc["vane_angle_deg"] =
        sample.vaneDeg;
  }

  if (ENABLE_DUST_SAMPLING) {

    doc["dust_adc_raw"] =
        sample.dustRaw;
  }

  doc["rain_tips_total"] =
      sample.rainTips;

  doc["wind_pulses_total"] =
      sample.windPulses;

  doc["wind_changes_total"] =
      sample.windChanges;

  doc["wind_pulse_hz"] =
      sample.windHz;

  doc["wind_input_high"] =
      sample.windHigh;

  doc["wind_verified"] =
      WIND_VERIFIED;
}


// =====================================================
// SEND HTTP JSON
// =====================================================

int sendJson(
    const char* method,
    const String& url,
    String body,
    String* responseBody
) {

  NetworkClientSecure tls;

  tls.useBuiltinCACertBundle();

  HTTPClient http;

  http.setConnectTimeout(
      12000
  );

  http.setTimeout(
      12000
  );

  if (
      !http.begin(
          tls,
          url
      )
  ) {

    return -1;
  }

  http.addHeader(
      "Content-Type",
      "application/json"
  );

  const int code =
      http.sendRequest(
          method,
          body
      );

  if (
      responseBody &&
      code > 0
  ) {

    *responseBody =
        http.getString();
  }

  http.end();

  return code;
}


// =====================================================
// FIREBASE EMAIL/PASSWORD SIGN-IN
// =====================================================

String signIn() {

  const String url =
      String(
          "https://identitytoolkit.googleapis.com/"
          "v1/accounts:signInWithPassword?key="
      ) +
      FIREBASE_API_KEY;

  JsonDocument request;

  request["email"] =
      DEVICE_EMAIL;

  request["password"] =
      DEVICE_PASSWORD;

  request["returnSecureToken"] =
      true;

  String body;
  String responseBody;

  serializeJson(
      request,
      body
  );

  const int code =
      sendJson(
          "POST",
          url,
          body,
          &responseBody
      );

  if (code != 200) {

    Serial.printf(
        "Firebase sign-in failed (%d)\n",
        code
    );

    Serial.println(
        responseBody
    );

    return "";
  }

  JsonDocument response;

  if (
      deserializeJson(
          response,
          responseBody
      )
  ) {

    return "";
  }

  String token =
      response["idToken"] | "";

  Serial.println(
      "Firebase sign-in successful."
  );

  return token;
}


// =====================================================
// FIREBASE UPLOAD TASK
// Writes BOTH:
// 1. latest
// 2. timestamped history
// =====================================================

void uploadTask(void*) {

  WiFi.mode(
      WIFI_STA
  );

  WiFi.setAutoReconnect(
      true
  );

  WiFi.begin(
      WIFI_NAME,
      WIFI_PASSWORD
  );


  String token;

  uint32_t signedInAt = 0;

  bool clockReady = false;


  for (;;) {

    // =================================
    // WIFI
    // =================================

    if (
        WiFi.status() !=
        WL_CONNECTED
    ) {

      Serial.println(
          "Waiting for WiFi..."
      );

      vTaskDelay(
          pdMS_TO_TICKS(
              15000
          )
      );

      if (
          WiFi.status() !=
          WL_CONNECTED
      ) {

        WiFi.reconnect();
      }

      continue;
    }


    // =================================
    // NTP CLOCK
    // =================================

    if (!clockReady) {

      configTime(
          0,
          0,
          "time.google.com",
          "pool.ntp.org"
      );

      struct tm clockTime;

      clockReady =
          getLocalTime(
              &clockTime,
              15000
          );

      if (!clockReady) {

        Serial.println(
            "Firebase waiting for clock sync."
        );

        vTaskDelay(
            pdMS_TO_TICKS(
                15000
            )
        );

        continue;
      }

      Serial.println(
          "Clock synchronized."
      );
    }


    // =================================
    // FIREBASE AUTH
    // =================================

    if (
        token.length() == 0 ||
        millis() -
        signedInAt >=
        TOKEN_RENEW_MS
    ) {

      token =
          signIn();

      if (
          token.length() == 0
      ) {

        Serial.println(
            "Firebase authentication failed."
        );

        vTaskDelay(
            pdMS_TO_TICKS(
                UPLOAD_INTERVAL_MS
            )
        );

        continue;
      }

      signedInAt =
          millis();
    }


    // =================================
    // GET MOST RECENT SENSOR SAMPLE
    // =================================

    Snapshot sample;

    if (
        xQueuePeek(
            latestSample,
            &sample,
            pdMS_TO_TICKS(
                1000
            )
        ) != pdTRUE
    ) {

      continue;
    }


    // =================================
    // BUILD JSON
    // =================================

    JsonDocument doc;

    weatherJson(
        doc,
        sample
    );

    // Firebase server timestamp
    // stored inside each record
    doc["received_at_ms"][".sv"] =
        "timestamp";


    String body;

    serializeJson(
        doc,
        body
    );


    // =================================================
    // 1. UPDATE LIVE / LATEST RECORD
    // =================================================

    const String latestUrl =
        String(DATABASE_URL) +
        "/stations/aws-01/latest.json"
        "?print=silent&auth=" +
        token;


    const int latestCode =
        sendJson(
            "PUT",
            latestUrl,
            body,
            nullptr
        );


    if (
        latestCode == 200 ||
        latestCode == 204
    ) {

      Serial.println(
          "Firebase latest updated."
      );

    } else {

      Serial.printf(
          "Firebase latest write failed (%d)\n",
          latestCode
      );

      if (latestCode == 401) {

        token = "";
      }
    }


    // =================================================
    // 2. SAVE HISTORICAL RECORD
    // =================================================

    const time_t unixNow =
        time(nullptr);


    if (unixNow > 0) {

      // Example history key:
      // 1796458030

      const String historyKey =
          String(
              static_cast<
                  unsigned long
              >(unixNow)
          );


      const String historyUrl =
          String(DATABASE_URL) +
          "/stations/aws-01/history/" +
          historyKey +
          ".json?print=silent&auth=" +
          token;


      const int historyCode =
          sendJson(
              "PUT",
              historyUrl,
              body,
              nullptr
          );


      if (
          historyCode == 200 ||
          historyCode == 204
      ) {

        Serial.print(
            "Firebase history saved: "
        );

        Serial.println(
            historyKey
        );

      } else {

        Serial.printf(
            "Firebase history write failed (%d)\n",
            historyCode
        );

        if (historyCode == 401) {

          token = "";
        }
      }

    } else {

      Serial.println(
          "History skipped: time unavailable."
      );
    }


    // =================================
    // WAIT 30 SECONDS
    // =================================

    vTaskDelay(
        pdMS_TO_TICKS(
            UPLOAD_INTERVAL_MS
        )
    );
  }
}


// =====================================================
// SETUP
// =====================================================

void setup() {

  Serial.begin(
      115200
  );


  // ---------------------------------
  // Dust sensor
  // ---------------------------------

  pinMode(
      DUST_LED_PIN,
      OUTPUT
  );

  digitalWrite(
      DUST_LED_PIN,
      LOW
  );


  if (
      ENABLE_DUST_SAMPLING
  ) {

    analogReadResolution(
        12
    );

    analogSetPinAttenuation(
        DUST_ADC_PIN,
        ADC_11db
    );

    analogRead(
        DUST_ADC_PIN
    );
  }


  delay(1500);


  Serial.println();
  Serial.println(
      "================================"
  );

  Serial.println(
      "Group 1 & 12 Weather Station"
  );

  Serial.println(
      "Firebase Latest + History"
  );

  Serial.println(
      "================================"
  );


  // ---------------------------------
  // Rain Hall sensor
  // ---------------------------------

  pinMode(
      HALL_PIN,
      INPUT_PULLUP
  );

  attachInterrupt(
      HALL_PIN,
      onRainPulse,
      FALLING
  );

  Serial.println(
      "Rain Hall sensor: GPIO6"
  );


  // ---------------------------------
  // Wind
  // ---------------------------------

  pinMode(
      WIND_PIN,
      INPUT_PULLUP
  );

  previousWindMs =
      millis();

  attachInterrupt(
      WIND_PIN,
      onWindChange,
      CHANGE
  );

  Serial.println(
      "Wind sensor: GPIO7"
  );


  // ---------------------------------
  // I2C sensors
  // ---------------------------------

  startSensors();


  // ---------------------------------
  // FreeRTOS queue
  // ---------------------------------

  latestSample =
      xQueueCreate(
          1,
          sizeof(Snapshot)
      );


  // ---------------------------------
  // Firebase task
  // ---------------------------------

  if (
      latestSample &&
      xTaskCreate(
          uploadTask,
          "firebase",
          12288,
          nullptr,
          tskIDLE_PRIORITY,
          nullptr
      ) == pdPASS
  ) {

    Serial.println(
        "Weather station started."
    );

  } else {

    Serial.println(
        "Firebase task could not start."
    );
  }
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {

  // Read sensors
  const Snapshot sample =
      readSensors();


  // Store latest sample for Firebase task
  if (latestSample) {

    xQueueOverwrite(
        latestSample,
        &sample
    );
  }


  // Print local readings
  JsonDocument local;

  weatherJson(
      local,
      sample
  );

  String line;

  serializeJson(
      local,
      line
  );

  Serial.println(
      line
  );
}