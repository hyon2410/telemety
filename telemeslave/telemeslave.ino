#include <SPI.h>
#include <LoRa.h>
#include <HardwareSerial.h>

// ESP32_Node_UART_to_LoRa.ino
// Mục đích: Nhận telemetry 20-byte từ STM32 qua UART1 -> kiểm tra header+checksum -> gửi nguyên gói qua LoRa
// Dùng Arduino framework, thư viện LoRa (sandeepmistry/arduino-LoRa)
// Thay đổi pins/tần số/baud nếu cần.


// ====== CẤU HÌNH ======
#define MCU_UART_NUM        1         // UART1: dùng HardwareSerial(1)
#define MCU_UART_RX_PIN     16        // RX pin connected to STM32 TX (thay theo board)
#define MCU_UART_TX_PIN     17        // TX pin connected to STM32 RX (nếu cần)
#define MCU_UART_BAUD       115200    // baud STM32 <> ESP32

// LoRa pins (ví dụ common: NSS=5, RST=14, DIO0=2) - chỉnh theo module/board
#define LORA_SCK    18
#define LORA_MISO   19
#define LORA_MOSI   23
#define LORA_SS     5
#define LORA_RST    14
#define LORA_DIO0   2

// Frequency (thay theo vùng): 433E6, 868E6, 915E6
#define LORA_FREQ   433E6

// Kích thước gói telemetry mong đợi
#define TELEMY_PKT_LEN 20
#define HEADER0 0x46
#define HEADER1 0x43

// ====== GLOBAL ======
HardwareSerial SerialMCU(MCU_UART_NUM);
uint8_t pktBuf[TELEMY_PKT_LEN];
uint8_t rxState = 0;           // state machine: 0 wait H0, 1 wait H1, 2...19 collect, 20 validate
uint8_t idx = 0;

unsigned long lastSendMs = 0;
unsigned long cnt_forwarded = 0;
unsigned long cnt_bad = 0;

void setup() {
  Serial.begin(115200);
  delay(10);
  Serial.println();
  Serial.println("=== ESP32 Node: UART -> LoRa bridge ===");

  // Serial MCU (UART1)
  SerialMCU.begin(MCU_UART_BAUD, SERIAL_8N1, MCU_UART_RX_PIN, MCU_UART_TX_PIN);
  Serial.printf("UART%d started (RX=%d TX=%d @ %lu)\n", MCU_UART_NUM, MCU_UART_RX_PIN, MCU_UART_TX_PIN, (unsigned long)MCU_UART_BAUD);

  // LoRa init
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI);
  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  Serial.print("Init LoRa @ ");
  Serial.print((unsigned long)LORA_FREQ);
  Serial.println(" Hz ...");
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("!! LoRa init failed. Check wiring and frequency.");
    while (1) { delay(1000); }
  }
  Serial.println("LoRa ready.");
}

uint8_t calc_checksum(const uint8_t *b) {
  uint8_t cs = 0xFF;
  for (int i = 0; i < TELEMY_PKT_LEN - 1; i++) cs -= b[i];
  return cs;
}

void forward_packet_via_lora(const uint8_t *b) {
  // Send raw 20 bytes as LoRa payload
  LoRa.beginPacket();
  LoRa.write(b, TELEMY_PKT_LEN);
  LoRa.endPacket();

  cnt_forwarded++;
  lastSendMs = millis();
  Serial.printf("[OK] forwarded packet #%lu\n", cnt_forwarded);
}

void flush_state_reset() {
  rxState = 0;
  idx = 0;
}

void loop() {
  // Read bytes from UART and feed state machine
  while (SerialMCU.available()) {
    uint8_t c = SerialMCU.read();

    switch (rxState) {
      case 0: // waiting for HEADER0
        if (c == HEADER0) {
          pktBuf[0] = c;
          idx = 1;
          rxState = 1;
        } // else ignore
        break;
      case 1: // waiting for HEADER1
        if (c == HEADER1) {
          pktBuf[1] = c;
          idx = 2;
          rxState = 2;
        } else {
          // not second header -> maybe this byte is HEADER0 (resync)
          if (c == HEADER0) {
            pktBuf[0] = c;
            idx = 1;
            rxState = 1;
          } else {
            rxState = 0;
            idx = 0;
          }
        }
        break;
      default: // collecting payload bytes
        pktBuf[idx++] = c;
        if (idx >= TELEMY_PKT_LEN) {
          // full packet received, validate checksum
          uint8_t cs = calc_checksum(pktBuf);
          if (cs == pktBuf[TELEMY_PKT_LEN - 1]) {
            // valid -> forward
            forward_packet_via_lora(pktBuf);
          } else {
            cnt_bad++;
            Serial.printf("[BAD] checksum mismatch (calc=0x%02X got=0x%02X) bad_count=%lu\n", cs, pktBuf[TELEMY_PKT_LEN - 1], cnt_bad);
            // optionally send NACK or log
          }
          flush_state_reset();
        }
        break;
    }
  }

  // Periodic status print
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 5000) {
    lastStatus = millis();
    Serial.printf("status: forwarded=%lu bad=%lu\n", cnt_forwarded, cnt_bad);
  }
}
