#include <Arduino.h>
/**
 * ESP32 Sender — Bidirectional UART ↔ ESP-NOW Bridge
 *
 * Hardware:
 *   F407 USART1 TX (PA9) → ESP32 GPIO16 (RX2)
 *   F407 USART1 RX (PB7) → ESP32 GPIO17 (TX2)   ← 需连接此线以支持下行
 *   F407 GND              → ESP32 GND
 *
 * Uplink:   Receives 75-byte telemetry packets from F407 at 115200 baud
 *           and forwards them via ESP-NOW to the receiver.
 * Downlink: Receives variable-length packets from receiver via ESP-NOW
 *           and forwards them to F407 via UART2 TX (text commands).
 *
 * Flashing: Arduino IDE → Board: "ESP32 Dev Module"
 */

#include <esp_now.h>
#include <WiFi.h>

/* ── UART config ─────────────────────────── */
#define UART_BAUD   115200
#define UART_RX_PIN 16      /* F407 TX → GPIO16 (ESP32 RX2) */
#define UART_TX_PIN 17      /* F407 RX → GPIO17 (ESP32 TX2) */

/* This MUST match TELEMETRY_PACKET_SIZE in telemetry.h */
#define PACKET_SIZE 75

/* Max downlink payload from PC (text commands are short) */
#define DOWNLINK_MAX 256

/* ── ESP-NOW broadcast MAC ───────────────── */
uint8_t broadcastMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* ── Uplink (F407 → ESP-NOW) state ───────── */
static uint8_t  pkt_buf[PACKET_SIZE];
static uint16_t pkt_idx     = 0;
static bool     pkt_locked  = false;   /* true = looking for next 0xAA */
static unsigned long pkt_count = 0;
static unsigned long err_count = 0;
static unsigned long down_count = 0;
static unsigned long last_report = 0;

/* ── ESP-NOW send callback ───────────────── */
static void onSend(const uint8_t *mac, esp_now_send_status_t status) {
  (void)mac;
  (void)status;
}

/* ── ESP-NOW receive callback (NEW: downlink path) ── */
static void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
  (void)mac;

  if (len <= 0 || len > DOWNLINK_MAX) return;

  /* Forward received data directly to F407 via UART2 TX */
  Serial2.write(data, len);
  down_count++;

  /* Quick blink: pull LED low briefly (active-low on many boards) */
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  delay(10);
  digitalWrite(LED_BUILTIN, HIGH);
}

/* ── SETUP ───────────────────────────────── */
void setup() {
  Serial.begin(115200);       /* USB serial for debug */
  delay(500);
  Serial.println("\n[ESP32 SENDER] Bidirectional UART↔ESP-NOW Bridge");

  /* Init UART2 — connected to F407 USART1 (bidirectional) */
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);
  Serial.printf("UART: RX=GPIO%d TX=GPIO%d @ %d baud, pkt=%d bytes\n",
                UART_RX_PIN, UART_TX_PIN, UART_BAUD, PACKET_SIZE);

  /* Init ESP-NOW */
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED — halting");
    while (1) { delay(1000); }
  }

  /* Register both send and receive callbacks */
  esp_now_register_send_cb(onSend);
  esp_now_register_recv_cb(onReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastMac, 6);
  peer.channel = 0;  /* auto */
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("ESP-NOW add peer FAILED — halting");
    while (1) { delay(1000); }
  }

  Serial.printf("ESP-NOW: broadcasting to FF:FF:FF:FF:FF:FF\n");
  Serial.println("Ready — bidirectional bridge active.\n");
}

/* ── LOOP ────────────────────────────────── */
void loop() {
  /* ── Read all available UART bytes ──────── */
  while (Serial2.available()) {
    uint8_t b = Serial2.read();

    if (!pkt_locked) {
      /* Hunt for sync byte */
      if (b == 0xAA) {
        pkt_buf[0] = b;
        pkt_idx    = 1;
        pkt_locked = true;
      }
    } else {
      pkt_buf[pkt_idx++] = b;

      if (pkt_idx >= PACKET_SIZE) {
        /* Full packet — send via ESP-NOW */
        esp_err_t err = esp_now_send(broadcastMac, pkt_buf, PACKET_SIZE);
        if (err == ESP_OK) {
          pkt_count++;
        } else {
          err_count++;
        }
        pkt_locked = false;
      }
    }
  }

  /* ── Status report every 2 seconds ──────── */
  unsigned long now = millis();
  if (now - last_report >= 2000) {
    last_report = now;
    Serial.printf("[SENDER] up=%lu  err=%lu  down=%lu  fps=~%lu\n",
                  pkt_count, err_count, down_count, pkt_count / 2);
  }
}
