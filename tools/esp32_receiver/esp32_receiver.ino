/**
 * ESP32 Receiver — ESP-NOW → USB Serial Bridge
 *
 * Hardware:
 *   Plug ESP32 into PC USB port.  It appears as a COM port (USB CDC).
 *   Chrome/Edge Web Serial API connects to this COM port.
 *
 * Receives 75-byte telemetry packets via ESP-NOW from the sender ESP32
 * and outputs the raw bytes to USB Serial for the browser to consume.
 *
 * The on-board LED blinks on each received packet.
 *
 * Flashing: Arduino IDE → Board: "ESP32 Dev Module"
 */

#include <esp_now.h>
#include <WiFi.h>

/* Must match telemetry.h */
#define PACKET_SIZE 75

#define LED_PIN 2   /* Built-in LED on most ESP32 dev boards */

static unsigned long pkt_count = 0;
static unsigned long err_count = 0;
static unsigned long byte_count = 0;
static unsigned long last_report = 0;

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
  digitalWrite(LED_PIN, LOW);   /* active-low on many boards */
}

/* ── SETUP ───────────────────────────────── */
void setup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  /* LED off */

  Serial.begin(921600);   /* USB CDC baud — ignored by hardware CDC but set for info */
  /* Flush any noise */
  delay(200);
  while (Serial.available()) Serial.read();

  /* Print receiver MAC for debug / optional pairing */
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.printf("\n[ESP32 RECEIVER] ESP-NOW→USB Bridge\n");
  Serial.printf("MAC: %s\n", WiFi.macAddress().c_str());
  Serial.printf("Packet size: %d bytes\n\n", PACKET_SIZE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init FAILED — halting");
    while (1) { delay(1000); }
  }

  esp_now_register_recv_cb(onReceive);
  Serial.println("Ready — waiting for ESP-NOW packets...\n");
}

/* ── LOOP ────────────────────────────────── */
void loop() {
  /* LED back on after each packet (simple pulse) */
  static unsigned long led_off_time = 0;
  if (digitalRead(LED_PIN) == LOW && millis() - led_off_time > 20) {
    digitalWrite(LED_PIN, HIGH);
  }

  /* Status report every 3 seconds */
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
    /* NOTE: status lines start with '[' so the browser parser ignores them
     * (it only looks for 0xAA sync bytes). */
  }

  delay(1);
}
