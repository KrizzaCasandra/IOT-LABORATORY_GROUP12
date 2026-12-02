#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ==========================
// LORA PINS
// ==========================
#define LORA_SS   5
#define LORA_RST  14
#define LORA_DIO0 26

#define LORA_SCK  18
#define LORA_MISO 19
#define LORA_MOSI 23

// I2C
#define SDA_PIN 21
#define SCL_PIN 22

LiquidCrystal_I2C lcd(0x27, 16, 2);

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

const int PAYLOAD_LEN = 9;

// ==========================
// UNPACK DATA
// ==========================
void unpackData(
  const uint8_t *b,
  EnvRecord &r
) {

  int16_t temp =
      (int16_t)((b[0] << 8) | b[1]);

  uint16_t humidity =
      ((uint16_t)b[2] << 8) | b[3];

  uint16_t pressure =
      ((uint16_t)b[4] << 8) | b[5];

  uint16_t light =
      ((uint16_t)b[6] << 8) | b[7];

  r.tempC =
      temp / 100.0;

  r.humPct =
      humidity / 100.0;

  r.presHpa =
      pressure / 10.0 + 800.0;

  r.lux =
      light * 10.0;

  r.flags =
      b[8];
}

// ==========================
// SETUP
// ==========================
void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("GROUP 12 - LAB 9");
  Serial.println("LoRa RECEIVER");

  // ==========================
  // LCD
  // ==========================
  Wire.begin(SDA_PIN, SCL_PIN);

  lcd.init();
  lcd.backlight();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("GROUP 12 LAB 9");

  lcd.setCursor(0, 1);
  lcd.print("Waiting LoRa...");

  // ==========================
  // LORA
  // ==========================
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

  if (!LoRa.begin(923E6)) {

    Serial.println(
      "LoRa initialization FAILED!"
    );

    lcd.clear();
    lcd.print("LoRa FAILED");

    while (1);
  }

  // Must match transmitter
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setSyncWord(0x34);

  Serial.println("LoRa initialized.");
  Serial.println("Waiting for packets...");
}

// ==========================
// LOOP
// ==========================
void loop() {

  int packetSize =
      LoRa.parsePacket();

  if (!packetSize)
    return;

  Serial.println();
  Serial.println(
    "------ PACKET RECEIVED ------"
  );

  uint8_t buffer[PAYLOAD_LEN];

  int index = 0;

  while (
    LoRa.available() &&
    index < PAYLOAD_LEN
  ) {

    buffer[index++] =
        LoRa.read();
  }

  if (index != PAYLOAD_LEN) {

    Serial.print(
      "Invalid payload size: "
    );

    Serial.println(index);

    return;
  }

  EnvRecord data;

  unpackData(buffer, data);

  // ==========================
  // RSSI AND SNR
  // ==========================
  int rssi =
      LoRa.packetRssi();

  float snr =
      LoRa.packetSnr();

  // ==========================
  // SERIAL OUTPUT
  // ==========================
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

  if (data.flags < 0x10)
    Serial.print("0");

  Serial.println(
    data.flags,
    HEX
  );

  Serial.print("RSSI: ");
  Serial.print(rssi);
  Serial.println(" dBm");

  Serial.print("SNR: ");
  Serial.print(snr, 2);
  Serial.println(" dB");

  Serial.println(
    "-----------------------------"
  );

  // ==========================
  // LCD PAGE 1
  // ==========================
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("T:");
  lcd.print(data.tempC, 1);
  lcd.print("C ");

  lcd.print("H:");
  lcd.print(data.humPct, 0);
  lcd.print("%");

  lcd.setCursor(0, 1);
  lcd.print("RSSI:");
  lcd.print(rssi);
  lcd.print("dBm");

  delay(2000);

  // ==========================
  // LCD PAGE 2
  // ==========================
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("P:");
  lcd.print(data.presHpa, 1);

  lcd.setCursor(0, 1);
  lcd.print("L:");
  lcd.print(data.lux, 0);
  lcd.print(" F:");
  lcd.print(data.flags, HEX);

  delay(2000);
}