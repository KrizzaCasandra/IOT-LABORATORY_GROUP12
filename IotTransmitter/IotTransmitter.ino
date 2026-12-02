#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <DHT.h>
#include <Adafruit_BMP280.h>
#include <BH1750.h>

// ==========================
// SENSOR PINS
// ==========================
#define DHT_PIN 4
#define DHT_TYPE DHT11

#define SDA_PIN 21
#define SCL_PIN 22

// ==========================
// LORA PINS
// ==========================
#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26

#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23

// ==========================
// OBJECTS
// ==========================
DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_BMP280 bmp;
BH1750 lightMeter;

// ==========================
// SENSOR RECORD
// ==========================
struct EnvRecord {
  float tempC;
  float humPct;
  float presHpa;
  float lux;
  uint8_t flags;
};

#define FLAG_TEMP     0x01
#define FLAG_HUMIDITY 0x02
#define FLAG_PRESSURE 0x04
#define FLAG_LIGHT    0x08

const int PAYLOAD_LEN = 9;

// ==========================
// PACK SENSOR DATA
// ==========================
void packData(const EnvRecord &r, uint8_t *b) {

  int16_t temp =
      (int16_t)(r.tempC * 100.0);

  uint16_t humidity =
      (uint16_t)(r.humPct * 100.0);

  uint16_t pressure =
      (uint16_t)((r.presHpa - 800.0) * 10.0);

  uint16_t light =
      (uint16_t)(r.lux / 10.0);

  b[0] = (temp >> 8) & 0xFF;
  b[1] = temp & 0xFF;

  b[2] = (humidity >> 8) & 0xFF;
  b[3] = humidity & 0xFF;

  b[4] = (pressure >> 8) & 0xFF;
  b[5] = pressure & 0xFF;

  b[6] = (light >> 8) & 0xFF;
  b[7] = light & 0xFF;

  b[8] = r.flags;
}

// ==========================
// SETUP
// ==========================
void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("GROUP 12 - LAB 9");
  Serial.println("LoRa TRANSMITTER");

  // I2C
  Wire.begin(SDA_PIN, SCL_PIN);

  // DHT11
  dht.begin();

  // BMP280
  if (!bmp.begin(0x76)) {
    Serial.println("BMP280 not detected!");
  } else {
    Serial.println("BMP280 OK");
  }

  // BH1750
  if (!lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE)) {
    Serial.println("BH1750 not detected!");
  } else {
    Serial.println("BH1750 OK");
  }

  // LoRa SPI
  SPI.begin(
    LORA_SCK,
    LORA_MISO,
    LORA_MOSI,
    LORA_SS
  );

  LoRa.setPins(
    LORA_SS,
    LORA_RST,
    LORA_DIO0
  );

  // 923 MHz - AS923
  if (!LoRa.begin(923E6)) {
    Serial.println("LoRa initialization FAILED!");
    while (1);
  }

  // Lab 9 parameters
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setSyncWord(0x34);
  LoRa.setTxPower(14);

  Serial.println("LoRa initialized.");
  Serial.println("Frequency: 923 MHz");
  Serial.println("Bandwidth: 125 kHz");
  Serial.println("Spreading Factor: SF7");
  Serial.println("Sync Word: 0x34");
  Serial.println("TX Power: 14 dBm");
}

// ==========================
// LOOP
// ==========================
void loop() {

  EnvRecord data;

  data.flags = 0x00;

  // Read sensors
  data.tempC = dht.readTemperature();
  data.humPct = dht.readHumidity();

  data.presHpa =
      bmp.readPressure() / 100.0F;

  data.lux =
      lightMeter.readLightLevel();

  // ==========================
  // CHECK SENSOR VALUES
  // ==========================
  if (isnan(data.tempC)) {
    data.tempC = 0;
    data.flags |= FLAG_TEMP;
  }

  if (isnan(data.humPct)) {
    data.humPct = 0;
    data.flags |= FLAG_HUMIDITY;
  }

  if (isnan(data.presHpa) ||
      data.presHpa < 300 ||
      data.presHpa > 1200) {

    data.presHpa = 800;
    data.flags |= FLAG_PRESSURE;
  }

  if (isnan(data.lux) ||
      data.lux < 0) {

    data.lux = 0;
    data.flags |= FLAG_LIGHT;
  }

  // ==========================
  // DISPLAY TRANSMITTER VALUES
  // ==========================
  Serial.println();
  Serial.println("------ SENSOR DATA ------");

  Serial.print("Temperature: ");
  Serial.print(data.tempC, 2);
  Serial.println(" C");

  Serial.print("Humidity: ");
  Serial.print(data.humPct, 2);
  Serial.println(" %");

  Serial.print("Pressure: ");
  Serial.print(data.presHpa, 2);
  Serial.println(" hPa");

  Serial.print("Light: ");
  Serial.print(data.lux, 2);
  Serial.println(" lux");

  Serial.print("Flags: 0x");
  if (data.flags < 0x10) Serial.print("0");
  Serial.println(data.flags, HEX);

  // ==========================
  // PACK INTO 9 BYTES
  // ==========================
  uint8_t payload[PAYLOAD_LEN];

  packData(data, payload);

  // ==========================
  // TRANSMIT
  // ==========================
  LoRa.beginPacket();

  for (int i = 0; i < PAYLOAD_LEN; i++) {
    LoRa.write(payload[i]);
  }

  LoRa.endPacket();

  Serial.println("9-byte packet transmitted.");
  Serial.println("-------------------------");

  delay(3000);
}