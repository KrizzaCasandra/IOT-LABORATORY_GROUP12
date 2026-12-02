 #include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

#include <Wire.h>
#include <SPI.h>
#include <SD.h>

#include <DHT.h>
#include <Adafruit_BMP280.h>
#include <BH1750.h>
#include <LiquidCrystal_I2C.h>

#include <time.h>

const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// Firebase Web API Key
const char* FIREBASE_API_KEY =
  "YOUR_FIREBASE_WEB_API_KEY";

// Firebase Authentication account
const char* FIREBASE_EMAIL =
  "YOUR_FIREBASE_EMAIL";

const char* FIREBASE_PASSWORD =
  "YOUR_FIREBASE_PASSWORD";

// IMPORTANT:
// Do NOT include https:// here
const char* FIREBASE_HOST =
  "lab8-b300a-default-rtdb.asia-southeast1.firebasedatabase.app";

// DEVICE ID
const char* DEVICE_ID = "g01-node-01";

// I2C
#define SDA_PIN 21
#define SCL_PIN 22

// DHT11
#define DHT_PIN 4
#define DHT_TYPE DHT11

// microSD
#define SD_CS   5
#define SD_SCK  18
#define SD_MISO 19
#define SD_MOSI 23

#define FLAG_TEMP     0x01
#define FLAG_HUMIDITY 0x02
#define FLAG_PRESSURE 0x04
#define FLAG_LIGHT    0x08

DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_BMP280 bmp;
BH1750 lightMeter;
LiquidCrystal_I2C lcd(0x27, 16, 2);
WebServer server(80);

String firebaseToken = "";
String firebaseUID = "";

unsigned long tokenTime = 0;

const unsigned long TOKEN_REFRESH_MS =
  50UL * 60UL * 1000UL;
unsigned long lastReadingTime = 0;

const unsigned long READ_INTERVAL = 5000;

struct EnvRecord {
  float tempC;
  float humPct;
  float presHpa;
  float lux;
  uint8_t flags;
  unsigned long timestamp;
};

EnvRecord currentData;

// FUNCTION PROTOTYPES
void connectWiFi();

bool authenticateFirebase();

bool firebasePut(
  String path,
  String json
);

void readSensors();
String createJSON();
void logToSD();
void updateLCD();
void setupWebServer();
void handleRoot();
unsigned long getUnixTime();
void printSensorData();
void publishFirebase();

void setup() {
  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("====================================");
  Serial.println("GROUP 12 - IOT LAB 10");
  Serial.println("Environmental Monitoring System");
  Serial.println("====================================");

  Wire.begin(SDA_PIN, SCL_PIN);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("GROUP 12 LAB 10");
  lcd.setCursor(0, 1);
  lcd.print("Starting...");

  dht.begin();

  if (!bmp.begin(0x76)) {

    Serial.println(
      "BMP280 not detected at 0x76"
    );

  } else {

    Serial.println("BMP280 detected.");

  }

  if (
    lightMeter.begin(
      BH1750::CONTINUOUS_HIGH_RES_MODE
    )
  ) {

    Serial.println("BH1750 detected.");

  } else {

    Serial.println("BH1750 not detected.");

  }

  SPI.begin(
    SD_SCK,
    SD_MISO,
    SD_MOSI,
    SD_CS
  );

  if (!SD.begin(SD_CS)) {

    Serial.println(
      "microSD initialization failed."
    );

  } else {

    Serial.println(
      "microSD initialized."
    );

    if (!SD.exists("/lab10.csv")) {

      File file =
        SD.open(
          "/lab10.csv",
          FILE_WRITE
        );

      if (file) {

        file.println(
          "ts,temp_C,hum_pct,pres_hPa,lux,flags"
        );

        file.close();
      }
    }
  }

  connectWiFi();

  configTime(
    0,
    0,
    "pool.ntp.org",
    "time.nist.gov"
  );

  Serial.println(
    "Waiting for network time..."
  );

  unsigned long startWait = millis();

  while (
    time(nullptr) < 100000 &&
    millis() - startWait < 15000
  ) {

    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    authenticateFirebase();

  }

 
  setupWebServer();

  Serial.println();
  Serial.println(
    "System ready."
  );

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("System Ready");
  lcd.setCursor(0, 1);

  if (WiFi.status() == WL_CONNECTED) {
    lcd.print("WiFi Connected");
  } else {
    lcd.print("WiFi Offline");
  }
  delay(1500);
}

void loop() {

  server.handleClient();

  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();

  }

  if (
    WiFi.status() == WL_CONNECTED &&
    (
      firebaseToken.length() == 0 ||
      millis() - tokenTime >
      TOKEN_REFRESH_MS
    )
  ) {

    authenticateFirebase();
  }

  if (
    millis() - lastReadingTime >=
    READ_INTERVAL
  ) {

    lastReadingTime = millis();
    readSensors();
    printSensorData();
    updateLCD();
    logToSD();

    // Send only if cloud is available
    if (
      WiFi.status() ==
      WL_CONNECTED &&
      firebaseToken.length() > 0
    ) {
      publishFirebase();
    } else {

      Serial.println(
        "Cloud unavailable. Local operation continues."
      );
    }
  }
}

void connectWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.println();
  Serial.print(
    "Connecting to WiFi: "
  );

  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);

  WiFi.begin(
    WIFI_SSID,
    WIFI_PASSWORD
  );

  int attempts = 0;

  while (
    WiFi.status() != WL_CONNECTED &&
    attempts < 20
  ) {

    delay(500);

    Serial.print(".");

    attempts++;
  }

  Serial.println();

  if (
    WiFi.status() ==
    WL_CONNECTED
  ) {

    Serial.println(
      "WiFi connected."
    );

    Serial.print(
      "IP Address: "
    );

    Serial.println(
      WiFi.localIP()
    );

  } else {

    Serial.println(
      "WiFi connection failed."
    );
  }
}

bool authenticateFirebase() {
  if (
    WiFi.status() !=
    WL_CONNECTED
  ) {

    return false;
  }
  Serial.println();
  Serial.println(
    "Authenticating with Firebase..."
  );
  HTTPClient http;
  String url =
    "https://identitytoolkit.googleapis.com/"
    "v1/accounts:signInWithPassword?key=";

  url += FIREBASE_API_KEY;
  http.begin(url);
  http.addHeader(
    "Content-Type",
    "application/json"
  );

  StaticJsonDocument<512> doc;
  doc["email"] =
    FIREBASE_EMAIL;
  doc["password"] =
    FIREBASE_PASSWORD;
  doc["returnSecureToken"] =
    true;
  String body;

  serializeJson(
    doc,
    body
  );

  int httpCode =
    http.POST(body);
  String response =
    http.getString();
  Serial.print(
    "Firebase Auth HTTP: "
  );
  Serial.println(httpCode);

  if (httpCode == 200) {
    StaticJsonDocument<2048>
      responseDoc;
    DeserializationError error =
      deserializeJson(
        responseDoc,
        response
      );

    if (error) {
      Serial.println(
        "Firebase JSON parsing failed."
      );

      http.end();
      return false;
    }

    firebaseToken =
      responseDoc["idToken"]
      .as<String>();

    firebaseUID =
      responseDoc["localId"]
      .as<String>();

    tokenTime =
      millis();

    Serial.println(
      "Firebase authentication successful."
    );

    Serial.print(
      "Firebase UID: "
    );

    Serial.println(
      firebaseUID
    );

    http.end();

    return true;

  } else {

    Serial.println(
      "Firebase authentication failed."
    );

    Serial.println(response);

    http.end();

    return false;
  }
}

// SENSOR READING
void readSensors() {

  currentData.flags = 0x00;

  // TEMPERATURE
  currentData.tempC =
    dht.readTemperature();

  if (
    isnan(
      currentData.tempC
    )
  ) {

    currentData.flags |=
      FLAG_TEMP;
  }

  // HUMIDITY
  currentData.humPct =
    dht.readHumidity();

  if (
    isnan(
      currentData.humPct
    )
  ) {

    currentData.flags |=
      FLAG_HUMIDITY;
  }

  // PRESSURE
  currentData.presHpa =
    bmp.readPressure() /
    100.0F;

  if (
    isnan(
      currentData.presHpa
    ) ||
    currentData.presHpa <
      300 ||
    currentData.presHpa >
      1200
  ) {

    currentData.flags |=
      FLAG_PRESSURE;
  }

  // LIGHT
  currentData.lux =
    lightMeter.readLightLevel();

  if (
    isnan(
      currentData.lux
    ) ||
    currentData.lux < 0
  ) {

    currentData.flags |=
      FLAG_LIGHT;
  }
  // TIMESTAMP
  currentData.timestamp =
    getUnixTime();
}

// GET UNIX TIME
unsigned long getUnixTime() {

  time_t now =
    time(nullptr);

  if (now < 100000) {

    return millis() / 1000;
  }

  return
    (unsigned long)now;
}

// PRINT SENSOR DATA
void printSensorData() {

  Serial.println();
  Serial.println(
    "--------- SENSOR DATA ---------"
  );

  Serial.print(
    "Time: "
  );

  Serial.print(
    currentData.timestamp
  );

  Serial.print(
    " | Temp: "
  );

  Serial.print(
    currentData.tempC,
    2
  );

  Serial.print(
    " C | Humidity: "
  );

  Serial.print(
    currentData.humPct,
    2
  );

  Serial.print(
    " % | Pressure: "
  );

  Serial.print(
    currentData.presHpa,
    2
  );

  Serial.print(
    " hPa | Light: "
  );

  Serial.print(
    currentData.lux,
    2
  );

  Serial.print(
    " lux | Flags: 0x"
  );

  if (
    currentData.flags <
    0x10
  ) {

    Serial.print("0");
  }

  Serial.println(
    currentData.flags,
    HEX
  );

  Serial.println(
    "-------------------------------"
  );
}

// CREATE JSON PAYLOAD
String createJSON() {

  StaticJsonDocument<512> doc;

  doc["deviceId"] =
    DEVICE_ID;

  doc["ts"] =
    currentData.timestamp;

  if (
    !isnan(
      currentData.tempC
    )
  ) {

    doc["tempC"] =
      currentData.tempC;

  } else {

    doc["tempC"] =
      nullptr;
  }

  if (
    !isnan(
      currentData.humPct
    )
  ) {

    doc["humPct"] =
      currentData.humPct;

  } else {

    doc["humPct"] =
      nullptr;
  }

  if (
    !isnan(
      currentData.presHpa
    )
  ) {

    doc["presHpa"] =
      currentData.presHpa;

  } else {

    doc["presHpa"] =
      nullptr;
  }

  if (
    !isnan(
      currentData.lux
    )
  ) {

    doc["lux"] =
      currentData.lux;

  } else {

    doc["lux"] =
      nullptr;
  }

  doc["flags"] =
    currentData.flags;

  String json;

  serializeJson(
    doc,
    json
  );

  return json;
}

// FIREBASE PUT
bool firebasePut(
  String path,
  String json
) {

  if (
    WiFi.status() !=
    WL_CONNECTED
  ) {

    return false;
  }

  if (
    firebaseToken.length() ==
    0
  ) {

    return false;
  }

  HTTPClient http;

  String url =
    "https://";

  url += FIREBASE_HOST;

  url += path;

  url += ".json?auth=";

  url += firebaseToken;

  http.begin(url);

  http.addHeader(
    "Content-Type",
    "application/json"
  );

  int httpCode =
    http.PUT(json);

  String response =
    http.getString();

  Serial.print(
    "Firebase PUT "
  );

  Serial.print(path);

  Serial.print(
    " -> HTTP "
  );

  Serial.println(httpCode);

  http.end();

  return (
    httpCode >= 200 &&
    httpCode < 300
  );
}

// FIREBASE PUBLISH
void publishFirebase() {

  if (
    firebaseUID.length() ==
    0
  ) {

    Serial.println(
      "Firebase UID unavailable."
    );

    return;
  }

  String json =
    createJSON();

  Serial.println(
    "JSON Payload:"
  );

  Serial.println(json);
  String basePath =
    "/devices/" +
    firebaseUID;

  // CURRENT
  bool currentOK =
    firebasePut(
      basePath +
      "/current",
      json
    );

  // HISTORY
  String historyPath =
    basePath +
    "/history/" +
    String(
      currentData.timestamp
    );

  bool historyOK =
    firebasePut(
      historyPath,
      json
    );

  // REGISTRY
  StaticJsonDocument<256>
    registryDoc;

  registryDoc["deviceId"] =
    DEVICE_ID;

  registryDoc["lastSeen"] =
    currentData.timestamp;

  registryDoc["status"] =
    "online";

  String registryJson;

  serializeJson(
    registryDoc,
    registryJson
  );

  bool registryOK =
    firebasePut(
      basePath +
      "/registry",
      registryJson
    );

  // -------------------------------------------------

  if (
    currentOK &&
    historyOK &&
    registryOK
  ) {

    Serial.println(
      "Firebase publish successful."
    );

  } else {

    Serial.println(
      "Firebase publish incomplete."
    );
  }
}

// MICROSD LOGGING
void logToSD() {

  if (!SD.begin(SD_CS)) {

    return;
  }

  File file =
    SD.open(
      "/lab10.csv",
      FILE_APPEND
    );

  if (!file) {

    Serial.println(
      "Unable to open SD log."
    );

    return;
  }

  file.print(
    currentData.timestamp
  );

  file.print(",");

  file.print(
    currentData.tempC,
    2
  );

  file.print(",");

  file.print(
    currentData.humPct,
    2
  );

  file.print(",");

  file.print(
    currentData.presHpa,
    2
  );

  file.print(",");

  file.print(
    currentData.lux,
    2
  );

  file.print(",");

  file.println(
    currentData.flags
  );

  file.close();
}

// LCD DISPLAY
void updateLCD() {

  lcd.clear();

  // PAGE 1
  lcd.setCursor(0, 0);

  lcd.print("T:");

  if (
    isnan(
      currentData.tempC
    )
  ) {

    lcd.print("ERR");

  } else {

    lcd.print(
      currentData.tempC,
      1
    );

    lcd.print("C");
  }

  lcd.setCursor(9, 0);

  lcd.print("H:");

  if (
    isnan(
      currentData.humPct
    )
  ) {

    lcd.print("ERR");

  } else {

    lcd.print(
      currentData.humPct,
      0
    );

    lcd.print("%");
  }

  lcd.setCursor(0, 1);

  lcd.print("P:");

  if (
    isnan(
      currentData.presHpa
    )
  ) {

    lcd.print("ERR");

  } else {

    lcd.print(
      currentData.presHpa,
      1
    );
  }

  delay(1200);

  // PAGE 2
  lcd.clear();

  lcd.setCursor(0, 0);

  lcd.print("Light:");

  if (
    isnan(
      currentData.lux
    )
  ) {

    lcd.print("ERR");

  } else {

    lcd.print(
      currentData.lux,
      0
    );

    lcd.print("lx");
  }

  lcd.setCursor(0, 1);

  lcd.print("Flags:0x");

  if (
    currentData.flags <
    0x10
  ) {

    lcd.print("0");
  }

  lcd.print(
    currentData.flags,
    HEX
  );

  delay(1200);
}

// LOCAL WEB SERVER
void setupWebServer() {

  server.on(
    "/",
    handleRoot
  );

  server.on(
    "/json",
    []() {

      server.send(
        200,
        "application/json",
        createJSON()
      );
    }
  );

  server.begin();

  Serial.println(
    "Local HTTP server started."
  );
}

// WEB DASHBOARD
void handleRoot() {

  String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>

<meta name="viewport"
content="width=device-width, initial-scale=1">

<title>
Environmental Monitoring Dashboard
</title>

<style>

body {
  font-family: Arial, sans-serif;
  background: #f5f5f5;
  text-align: center;
}

.container {
  max-width: 750px;
  margin: auto;
}

.card {
  background: white;
  padding: 18px;
  margin: 12px;
  border-radius: 12px;
}

.big {
  font-size: 42px;
  font-weight: bold;
}

.grid {
  display: grid;
  grid-template-columns:
    repeat(3, 1fr);
}

.value {
  font-size: 22px;
  font-weight: bold;
}

</style>

</head>

<body>

<div class="container">

<h2>
Environmental Monitoring Dashboard
</h2>

<div class="card">

<h3>
Temperature
</h3>

<div class="big">
)rawliteral";

  html +=
    String(
      currentData.tempC,
      2
    );

  html += R"rawliteral(
 °C
</div>

</div>

<div class="grid">

<div class="card">

Humidity<br>

<div class="value">
)rawliteral";

  html +=
    String(
      currentData.humPct,
      2
    );

  html += R"rawliteral(
 %
</div>

</div>

<div class="card">

Pressure<br>

<div class="value">
)rawliteral";

  html +=
    String(
      currentData.presHpa,
      2
    );

  html += R"rawliteral(
 hPa
</div>

</div>

<div class="card">

Light<br>

<div class="value">
)rawliteral";

  html +=
    String(
      currentData.lux,
      2
    );

  html += R"rawliteral(
 lux
</div>

</div>

</div>

<div class="card">

Device:
)rawliteral";

  html += DEVICE_ID;

  html += "<br>Timestamp: ";

  html +=
    String(
      currentData.timestamp
    );

  html += "<br>Flags: 0x";

  if (
    currentData.flags <
    0x10
  ) {

    html += "0";
  }

  html +=
    String(
      currentData.flags,
      HEX
    );

  html += R"rawliteral(

</div>

</div>

<script>

setTimeout(
  function() {
    location.reload();
  },
  5000
);

</script>

</body>
</html>
)rawliteral";

  server.send(
    200,
    "text/html",
    html
  );
}
