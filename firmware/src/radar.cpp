// Wi-Fi radar, serial-only version for a plain ESP32 (no screen, no touch).
//
// Senses movement in a room through the Wi-Fi links between this board and your own routers,
// without connecting to any of them, so it needs no password. For each router in turn for
// 200 ms: tune to its channel and send it a small frame every few milliseconds. The router
// acknowledges each one, and each acknowledgement carries channel state information (CSI).
// A person moving near the path between board and router changes it. Each path learns its
// own still level; the LED lights and the serial log says MOVEMENT when any path is well
// above it.
//
// Every router (access point) broadcasting NETWORK_NAME on 2.4 GHz is used, up to MAXP.
//
// On start-up, and after "recal", there is a 10 second countdown (so you can leave the
// room), then 3 seconds of calibration: keep still while it learns the quiet level.
//
// Serial commands (115200 baud, end with Enter):
//   log    turn the 100 ms log lines on/off
//   recal  10 s countdown, then recalibrate
//   test   cued still/walk test
#include <Arduino.h>
#include <WiFi.h>
#include <math.h>
#include "esp_wifi.h"

#define NETWORK_NAME "home"                 // your Wi-Fi network name (2.4 GHz)
#define LED_PIN 2                           // onboard LED on most ESP32 dev boards

enum { SUB = 64, MAXP = 4, HIST = 40 };
static const uint32_t DWELL_MS = 200, SETTLE_MS = 15, POKE_MS = 15, WINDOW_MS = 2000;
static const uint32_t COUNTDOWN_MS = 10000;
static const int CALIB_SAMPLES = 30;        // 100 ms each: 3 s

struct Path {
  char name[33];
  uint8_t bssid[6];
  int channel;
  float amp[HIST][SUB];                     // recent CSI amplitudes, newest at head
  uint32_t at[HIST];
  int head, filled;
  uint32_t count;
  int8_t rssi;
  float baseline, calibSum, last;
  uint32_t lastOver;
};
static Path path[MAXP];
static int nPaths;
static volatile int current = -1;           // the path being poked now
static volatile uint32_t hopAt;
static TaskHandle_t hopHandle;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static void onCsi(void *, wifi_csi_info_t *d) {
  int p = current;
  if (p < 0 || d->len < 2 * SUB || millis() - hopAt < SETTLE_MS) return;
  static const uint8_t zero[6] = {0};
  // Acknowledgements carry no sender address; anything else must come from the router.
  if (memcmp(d->mac, zero, 6) && memcmp(d->mac, path[p].bssid, 6)) return;
  if (d->rx_ctrl.rssi < -80) return;        // garbled frames
  float amp[SUB], sum = 0;
  for (int k = 0; k < SUB; k++) {
    float im = d->buf[2 * k], re = d->buf[2 * k + 1];
    amp[k] = sqrtf(im * im + re * re);
    sum += amp[k];
  }
  if (sum < 1) return;
  for (int k = 0; k < SUB; k++) amp[k] *= SUB / sum;
  portENTER_CRITICAL_ISR(&lock);
  Path &x = path[p];
  memcpy(x.amp[x.head], amp, sizeof amp);
  x.at[x.head] = millis();
  x.head = (x.head + 1) % HIST;
  if (x.filled < HIST) x.filled++;
  x.count++;
  x.rssi = d->rx_ctrl.rssi;
  portEXIT_CRITICAL_ISR(&lock);
}

// Hop between the paths, poking each router while on its channel.
static void hopTask(void *) {
  uint8_t me[6];
  esp_wifi_get_mac(WIFI_IF_STA, me);
  uint8_t f[40];
  for (int i = 0;; i = (i + 1) % nPaths) {
    current = -1;
    esp_wifi_set_channel(path[i].channel, WIFI_SECOND_CHAN_NONE);
    hopAt = millis();
    current = i;
    // A probe request addressed to the router, offering only OFDM rates, so its replies
    // use the modulation that carries CSI.
    memset(f, 0, sizeof f);
    f[0] = 0x40;
    memcpy(f + 4, path[i].bssid, 6);
    memcpy(f + 10, me, 6);
    memcpy(f + 16, path[i].bssid, 6);
    const uint8_t body[] = {0, 0, 1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c};
    memcpy(f + 24, body, sizeof body);
    while (millis() - hopAt < DWELL_MS) {
      esp_wifi_80211_tx(WIFI_IF_STA, f, 24 + sizeof body, true);
      vTaskDelay(pdMS_TO_TICKS(POKE_MS));
    }
  }
}

// How much one path is changing: per sub-carrier standard deviation over the last 2 s,
// relative to its level, averaged (percent). -1 if too few readings.
static float movement(int p, int *n) {
  static float r[HIST][SUB];
  static uint32_t at[HIST];
  static int idx[HIST];
  int filled;
  portENTER_CRITICAL(&lock);
  filled = path[p].filled;
  memcpy(r, path[p].amp, sizeof r);
  memcpy(at, path[p].at, sizeof at);
  portEXIT_CRITICAL(&lock);
  uint32_t now = millis();
  int m = 0;
  for (int i = 0; i < filled; i++) if (now - at[i] < WINDOW_MS) idx[m++] = i;
  *n = m;
  if (m < 10) return -1;
  float tot = 0;
  int used = 0;
  for (int k = 0; k < SUB; k++) {
    float mean = 0, v = 0;
    for (int j = 0; j < m; j++) mean += r[idx[j]][k];
    mean /= m;
    if (mean < 0.2f) continue;
    for (int j = 0; j < m; j++) v += (r[idx[j]][k] - mean) * (r[idx[j]][k] - mean);
    tot += sqrtf(v / m) / mean;
    used++;
  }
  return used ? 100 * tot / used : -1;
}

static float threshold(const Path &p) { return p.baseline + fmaxf(1.5f, 0.5f * p.baseline); }

// ---- the cued test (serial "test") -----------------------------------------------------
static const char *STEP[] = {"KEEP STILL", "WALK AROUND", "KEEP STILL", "WALK AROUND", "KEEP STILL"};
static uint32_t testStart;
static const char *testStep() {
  if (!testStart) return NULL;
  uint32_t t = millis() - testStart;
  if (t < 3000) return "GET READY";
  int i = (t - 3000) / 10000;
  if (i >= 5) { testStart = 0; Serial.println("test done"); return NULL; }
  return STEP[i];
}

// ---- calibration and countdown -------------------------------------------------------------
static int calibN;                          // > 0 while learning the still level
static uint32_t countdownEnd;               // non-zero while counting down to calibration
static bool logging = true;                 // "log" toggles the line every 100 ms

static void startCountdown() {
  calibN = 0;
  countdownEnd = millis() + COUNTDOWN_MS;
}

static void startCalibration() {
  calibN = 1;
  for (int i = 0; i < nPaths; i++) path[i].calibSum = 0;
}

// ---- serial commands ---------------------------------------------------------------------
static void handleSerial() {
  static char line[24];
  static int len;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[len] = 0;
      if (!strcmp(line, "test")) testStart = millis();
      else if (!strcmp(line, "log")) logging = !logging;
      else if (!strcmp(line, "recal")) startCountdown();
      else if (len) Serial.println("commands: log, recal, test");
      len = 0;
    } else if (len < 23) line[len++] = c;
  }
}

// ---- finding the routers ---------------------------------------------------------------
// Every 2.4 GHz access point called NETWORK_NAME, strongest first, up to MAXP.
static bool findPaths() {
  nPaths = 0;
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n && nPaths < MAXP; i++) {
    if (WiFi.channel(i) > 14 || WiFi.SSID(i) != NETWORK_NAME) continue;
    Path &p = path[nPaths];
    strlcpy(p.name, NETWORK_NAME, sizeof p.name);
    memcpy(p.bssid, WiFi.BSSID(i), 6);
    p.channel = WiFi.channel(i);
    Serial.printf("path %d: %s ch %d %d dBm\n", nPaths, p.name, p.channel, (int)WiFi.RSSI(i));
    nPaths++;
  }
  if (!nPaths) {
    Serial.printf("Network '%s' not found on 2.4 GHz. Networks I can see:\n", NETWORK_NAME);
    for (int i = 0; i < n; i++)
      if (WiFi.channel(i) <= 14 && WiFi.SSID(i).length())
        Serial.printf("  '%s' ch %d %d dBm\n", WiFi.SSID(i).c_str(), (int)WiFi.channel(i), (int)WiFi.RSSI(i));
  }
  WiFi.scanDelete();
  return nPaths > 0;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nWi-Fi radar (serial only). Commands: log, recal, test");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_stop();                          // the raw frame rate is set while stopped
  esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M);
  esp_wifi_start();
  delay(500);
  while (!findPaths()) delay(3000);         // keep looking until the network is in range
  wifi_csi_config_t c = {};
  c.lltf_en = true;
  c.channel_filter_en = false;
  c.dump_ack_en = true;                     // acknowledgements carry CSI too
  esp_wifi_set_csi_config(&c);
  esp_wifi_set_csi_rx_cb(onCsi, NULL);
  esp_wifi_set_csi(true);
  wifi_promiscuous_filter_t f = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous(true);
  xTaskCreatePinnedToCore(hopTask, "hop", 4096, NULL, 5, &hopHandle, 0);
  Serial.printf("%d Wi-Fi path(s).\n", nPaths);
  startCountdown();
}

void loop() {
  handleSerial();

  // Countdown: the LED blinks, so you can get out of the way.
  if (countdownEnd) {
    int32_t left = (int32_t)(countdownEnd - millis());
    if (left > 0) {
      static int shown = -1;
      int secs = (left + 999) / 1000;
      if (secs != shown) {
        shown = secs;
        Serial.printf("Calibrating in %d s - leave the room and keep still...\n", secs);
      }
      //digitalWrite(LED_PIN, (millis() / 250) & 1);
      digitalWrite(LED_PIN, (COUNTDOWN_MS - left) % 1000 < 150);
      delay(10);
      return;
    }
    countdownEnd = 0;
    Serial.println("Calibrating (3 s)...");
    startCalibration();
  }

  static uint32_t last;
  if (millis() - last < 100) { delay(5); return; }
  last = millis();

  bool seen = false;
  char out[200];
  int o = snprintf(out, sizeof out, "paths");
  for (int i = 0; i < nPaths; i++) {
    int n;
    float m = movement(i, &n);
    Path &p = path[i];
    p.last = m;
    if (m >= 0) {
      if (calibN) { if (calibN > 5) p.calibSum += m; }
      else if (m > threshold(p)) p.lastOver = millis();
      else p.baseline += 0.005f * (m - p.baseline);
    }
    if (!calibN && p.lastOver && millis() - p.lastOver < 1500) seen = true;
    if (o < (int)sizeof out)
      o += snprintf(out + o, sizeof out - o, "  %d:%.1f/%.1f(%d)", i, m, calibN ? 0 : threshold(p), n);
  }
  if (calibN && ++calibN > CALIB_SAMPLES) {
    for (int i = 0; i < nPaths; i++) path[i].baseline = path[i].calibSum / (CALIB_SAMPLES - 5);
    calibN = 0;
    Serial.println("Calibrated. Watching.");
  }

  static bool wasSeen;
  if (calibN) wasSeen = false;
  else if (seen != wasSeen) {
    wasSeen = seen;
    Serial.println(seen ? ">>> MOVEMENT DETECTED" : "--- quiet");
  }
  digitalWrite(LED_PIN, seen ? HIGH : LOW);

  const char *step = testStep();
  if (logging || testStart)
    Serial.printf("%s  state %s  step %s\n", out, calibN ? "calibrating" : seen ? "seen" : "quiet",
                  step ? step : "-");
}