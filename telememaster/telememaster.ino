#include <LoRa.h>

// ==========================
// CONFIG
// ==========================
#define LORA_SCK    18
#define LORA_MISO   19
#define LORA_MOSI   23
#define LORA_SS     5
#define LORA_RST    14
#define LORA_DIO0   2

#define LORA_FREQ   433E6
#define PKT_LEN     20

// ==========================
// UTILS
// ==========================
int16_t read_i16(uint8_t *b) {
  return (int16_t)(b[0] | (b[1] << 8));
}
uint16_t read_u16(uint8_t *b) {
  return (uint16_t)(b[0] | (b[1] << 8));
}

uint8_t calc_checksum(uint8_t *buf) {
  uint8_t cs = 0xFF;
  for (int i = 0; i < 19; i++) cs -= buf[i];
  return cs;
}

// ==========================
// DECODE FUNCTIONS
// ==========================
void decodeAHRS(uint8_t *b) {
  float roll  = read_i16(&b[3]) / 100.0f;
  float pitch = read_i16(&b[5]) / 100.0f;
  float yaw   = read_u16(&b[7]) / 100.0f;
  float alt   = read_i16(&b[9]) / 10.0f;

    int32_t lat = (int32_t)( (uint32_t)b[11] |
                           (uint32_t)b[12] << 8 |
                           (uint32_t)b[13] << 16 |
                           (uint32_t)b[14] << 24 );

  int32_t lon = (int32_t)( (uint32_t)b[15] |
                           (uint32_t)b[16] << 8 |
                           (uint32_t)b[17] << 16 |
                           (uint32_t)b[18] << 24 );

  Serial.println("=== AHRS DATA ===");
  Serial.printf("Roll: %.2f\n", roll);
  Serial.printf("Pitch: %.2f\n", pitch);
  Serial.printf("Yaw: %.2f\n", yaw);
  Serial.printf("Altitude: %.2f\n", alt);

  Serial.printf("Latitude: %ld\n", lat);
  Serial.printf("Longitude: %ld\n", lon);
  Serial.println("=================");
}


void decodeGPS(uint8_t *b) {
  int32_t lat = (int32_t)( (uint32_t)b[3] |
                           (uint32_t)b[4] << 8 |
                           (uint32_t)b[5] << 16 |
                           (uint32_t)b[6] << 24 );

  int32_t lon = (int32_t)( (uint32_t)b[7] |
                           (uint32_t)b[8] << 8 |
                           (uint32_t)b[9] << 16 |
                           (uint32_t)b[10] << 24 );

  float batt = read_u16(&b[11]) / 100.0f;

  int swA = b[13];
  int swC = b[14];
  int failsafe = b[15];

  Serial.println("=== GPS DATA ===");
  Serial.printf("Latitude: %ld\n", lat);
  Serial.printf("Longitude: %ld\n", lon);
  Serial.printf("Battery: %.2f V\n", batt);

  Serial.printf("SwA: %d\n", swA);
  Serial.printf("SwC: %d\n", swC);
  Serial.printf("FailSafe: %d\n", failsafe);
  Serial.println("=================");
}


// ==========================
// SETUP
// ==========================
void setup() {
  Serial.begin(115200);
  delay(10);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa init fail!");
    while (1);
  }

  Serial.println("Gateway ready!");
}


// ==========================
// LOOP
// ==========================
void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize == PKT_LEN) {

    uint8_t buf[PKT_LEN];
    for (int i = 0; i < PKT_LEN; i++) buf[i] = LoRa.read();

    if (buf[0] != 0x46 || buf[1] != 0x43) {
      Serial.println("Bad header");
      return;
    }

    uint8_t cs = calc_checksum(buf);
    if (cs != buf[19]) {
      Serial.println("Checksum FAIL");
      return;
    }

    uint8_t ID = buf[2];

    if (ID == 0x10) decodeAHRS(buf);
    else if (ID == 0x11) decodeGPS(buf);
    else Serial.printf("Unknown ID: %02X\n", ID);
  }
}
