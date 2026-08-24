
#include <Wire.h>
#include <SPI.h>
#include <RadioLib.h>
#include <Adafruit_BME680.h>
#include <Adafruit_NeoPixel.h>
#include <TinyGPS++.h>

#define LORA_NSS    3
#define LORA_DIO1   23
#define LORA_RST    11
#define LORA_BUSY   22
#define SPI_SCK     21
#define SPI_MOSI    18
#define SPI_MISO    19
#define I2C_SDA     6
#define I2C_SCL     7
#define NEO_PIN     2
#define CO_ADC_PIN  0
#define CO_HEATER   1
#define GPS_RX      4
#define GPS_TX      5
#define LED_PIN     10

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
LoRaWANNode node(&radio, &US915);

// TTN OTAA
uint64_t joinEUI = 0x3318932481924012;
uint64_t devEUI  = 0x70B3D57ED0078C91;

uint8_t appKey[] = { 0xFF, 0x10, 0x67, 0x04, 0xD6, 0x38, 0xF2, 0xFE,
                     0xAC, 0xD9, 0x9C, 0x52, 0x08, 0x19, 0x59, 0xD7 };

uint8_t nwkKey[] = { 0xFF, 0x10, 0x67, 0x04, 0xD6, 0x38, 0xF2, 0xFE,
                     0xAC, 0xD9, 0x9C, 0x52, 0x08, 0x19, 0x59, 0xD7 };

Adafruit_BME680 bme;
Adafruit_NeoPixel px(1, NEO_PIN, NEO_GRB + NEO_KHZ800);
TinyGPSPlus gps;

uint8_t payload[15];
bool joined = false;
const uint32_t INTERVALO = 120;

// NeoPixel
void neo(uint8_t r, uint8_t g, uint8_t b) { px.setPixelColor(0, px.Color(r,g,b)); px.show(); }
void neoOff() { neo(0,0,0); }
void flash(uint8_t r, uint8_t g, uint8_t b, int ms) { neo(r,g,b); delay(ms); neoOff(); }

// JOIN
void doJoin() {
  node.beginOTAA(joinEUI, devEUI, nwkKey, appKey);

  for (int i = 0; i < 30; i++) {
    Serial.print(F("Join #")); Serial.println(i + 1);

    for (int b = 0; b < 40; b += 4) { neo(b, b/2, 0); delay(30); }
    for (int b = 40; b > 0; b -= 4) { neo(b, b/2, 0); delay(30); }

    if (node.activateOTAA() == RADIOLIB_ERR_NONE) {
      joined = true;
      node.setDatarate(3);
      Serial.println(F("JOIN OK"));
      flash(0, 50, 0, 3000);
      return;
    }

    Serial.println(F("Join fallo"));
    flash(50, 0, 0, 300);
    delay(15000 + random(5000));
  }
}

// GPS
void readGPS() {
  unsigned long t = millis();
  while (millis() - t < 3000) {
    while (Serial1.available()) gps.encode(Serial1.read());
  }
  digitalWrite(LED_PIN, gps.location.isValid() ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  analogReadResolution(12);
  pinMode(CO_HEATER, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(CO_HEATER, LOW);
  digitalWrite(LED_PIN, LOW);

  px.begin(); px.clear(); px.show();

  Serial1.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI, LORA_NSS);
  Wire.begin(I2C_SDA, I2C_SCL);

  bme.begin(0x77, &Wire);
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);

  pinMode(LORA_RST, OUTPUT);
  digitalWrite(LORA_RST, LOW); delay(10);
  digitalWrite(LORA_RST, HIGH); delay(100);

  radio.begin(915.0, 125.0, 7, 5, 0x12, 22, 8, 0, false);
  radio.setDio2AsRfSwitch(true);

  doJoin();
}

void loop() {
  if (!joined) { doJoin(); if (!joined) { delay(30000); return; } }

  // Sensores
  bme.performReading();
  int16_t  t = bme.temperature * 100;
  uint8_t  h = bme.humidity;

  digitalWrite(CO_HEATER, HIGH);
  delay(5000);
  uint16_t c = (analogRead(CO_ADC_PIN) * 3300) / 4095;
  digitalWrite(CO_HEATER, LOW);

  readGPS();

  // Payload binario
  payload[0] = t >> 8;   payload[1] = t;
  payload[2] = h;
  payload[3] = c >> 8;   payload[4] = c;

  if (gps.location.isValid()) {
    int32_t lat = gps.location.lat() * 1e7;
    int32_t lon = gps.location.lng() * 1e7;
    int16_t alt = gps.altitude.meters();
    payload[5]=(lat>>24); payload[6]=(lat>>16); payload[7]=(lat>>8); payload[8]=lat;
    payload[9]=(lon>>24); payload[10]=(lon>>16); payload[11]=(lon>>8); payload[12]=lon;
    payload[13]=alt>>8;   payload[14]=alt;
  } else {
    memset(&payload[5], 0, 10);
  }

  // Enviar
  neo(0, 0, 50);  // azul
  int state = node.sendReceive(payload, sizeof(payload));

  if (state >= 0) {
    flash(0, 50, 0, 2000);   // VERDE 2s = OK
    Serial.println(F("OK"));
  } else {
    flash(50, 0, 0, 2000);   // ROJO 2s = error
    Serial.print(F("E:")); Serial.println(state);
  }

  // Heartbeat — LED GPIO10 parpadea
  neoOff();
  for (uint32_t i = 0; i < INTERVALO; i++) {
    digitalWrite(LED_PIN, HIGH); delay(500);
    digitalWrite(LED_PIN, LOW);  delay(500);
  }
}