#include <Arduino.h>
/**
 * ESP32 Receiver — ESP-NOW ↔ USB Serial Bidirectional Bridge
 *
 * Hardware:
 *   Plug ESP32 into PC USB port.  It appears as a COM port (USB CDC).
 *   Chrome/Edge Web Serial API connects to this COM port.
 *
 * Uplink:   ESP-NOW → USB Serial (telemetry to PC browser)
 * Downlink: USB Serial → ESP-NOW (commands from PC to sender → F407)
 *
 * The on-board LED blinks on each received packet.
 *
 * Flashing: Arduino IDE → Board: "ESP32 Dev Module"
 */

#include <esp_now.h>
#include <WiFi.h>

/* Must match TELEMETRY_PACKET_SIZE in telemetry.h */
#define PACKET_SIZE 75
#define DOWNLINK_BUF_SIZE 256

#define LED_PIN 2   /* Built-in LED on most ESP32 dev boards */

/* ── ESP-NOW broadcast MAC ───────────────── */
uint8_t broadcastMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static unsigned long pkt_count = 0;
static unsigned long err_count = 0;
static unsigned long byte_count = 0;
static unsigned long last_report = 0;
static bool esp_now_ready = false;

/* ── ESP-NOW send callback ───────────────── */
static void onSend(const uint8_t *mac, esp_now_send_status_t status) {
  (void)mac;
  (void)status;
}

/* ── ESP-NOW receive callback ────────────── */
static void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
  (void)mac;

  if (len != PACKET_SIZE) {
    err_count++;
    return;
  }

  /* Forward raw bytes to USB Serial → PC browser */
  Serial.write(data, len);

  pkt_count++;
  byte_count += len;

  /* Brief LED flash */
  digitalWrite(LED_PIN, LOW);
}

/* ── SETUP ───────────────────────────────── */
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  /* LED off */

  Serial.begin(921600);
  delay(200);
  while (Serial.available()) Serial.read();

  /* Print receiver MAC for debug */
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.printf("\n[ESP32 RECEIVER] ESP-NOW↔USB Bidirectional Bridge\n");
  Serial.printf("MAC: %s\n", WiFi.macAddress().c_str());
  Serial.printf("Packet size: %d bytes\n\n", PACKET_SIZE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED — halting");
    while (1) { delay(1000); }
  }

  esp_now_register_send_cb(onSend);
  esp_now_register_recv_cb(onReceive);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastMac, 6);
  peer.channel = 0;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("ESP-NOW add peer FAILED — halting");
    while (1) { delay(1000); }
  }

  esp_now_ready = true;
  Serial.println("Ready — bidirectional bridge active.\n");
}

/* ── LOOP ────────────────────────────────── */
void loop() {
  /* LED back on after each packet (simple pulse) */
  static unsigned long led_off_time = 0;
  if (digitalRead(LED_PIN) == LOW && millis() - led_off_time > 20) {
    digitalWrite(LED_PIN, HIGH);
  }

  /* ── Downlink: Read from USB Serial, forward via ESP-NOW ── */
  if (esp_now_ready && Serial.available()) {
    uint8_t buf[DOWNLINK_BUF_SIZE];
    size_t  n = 0;

    while (Serial.available() && n < DOWNLINK_BUF_SIZE) {
      int c = Serial.read();
      if (c < 0) break;
      buf[n++] = (uint8_t)c;
    }

    if (n > 0) {
      /* Send to sender ESP32 via ESP-NOW broadcast */
      esp_err_t err = esp_now_send(broadcastMac, buf, n);
      if (err == ESP_OK) {
        led_off_time = millis();
        digitalWrite(LED_PIN, LOW);
      }
    }
  }

  /* ── Status report every 3 seconds ──────── */
  unsigned long now = millis();
  if (now - last_report >= 3000) {
    last_report = now;
    led_off_time = now;
    digitalWrite(LED_PIN, LOW);
    Serial.printf("[RCVR] pkts=%lu  err=%lu  kB=%.1f  fps=~%lu\n",
                  pkt_count, err_count,
                  byte_count / 1000.0,
                  pkt_count / 3);
    byte_count = 0;
  }

  delay(1);
}
