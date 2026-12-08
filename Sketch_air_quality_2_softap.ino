#include <WiFi.h>
#include <DHT.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_timer.h>
#include <math.h>

// -------- Pin & Sensor Configuration --------
#define MQ135_PIN   34
#define DHTPIN      4
#define DHTTYPE     DHT22
#define BUTTON_PIN  0         // Onboard ESP32 BOOT button (active LOW)

// -------- OLED (128x64 I2C) Configuration --------
#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_ADDR     0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

DHT dht(DHTPIN, DHTTYPE);

// -------- SoftAP & TCP Server Config --------
const char* AP_SSID     = "ESP32_AirMonitor_AP";
const char* AP_PASSWORD = "AirMonitorPassword123";
const uint16_t TCP_PORT = 4210;

const uint8_t MAX_CLIENTS = 4;
WiFiServer server(TCP_PORT);
WiFiClient clients[MAX_CLIENTS];

// -------- Baselines, Moderation & Scaling --------
constexpr float TEMP_BASELINE_C   = 25.0f;
constexpr float TEMP_SPAN_C       = 15.0f;   // 25C -> 0%, 40C -> 100%

// ~0.90V on 12-bit 3.3V ADC is ~1117; ignore fluctuations up to ~0.95V (~1177)
constexpr float GAS_DEADBAND_RAW  = 60.0f;   // ~0.05V deadband above baseline
constexpr float GAS_ACTIVE_SPAN   = 1200.0f; // Smoother scaling (~0.20V rise ~ 20%)

float gasBaselineRaw = 1117.0f;

// -------- Timing & Views --------
constexpr unsigned long SAMPLE_INTERVAL_MS  = 2000;
constexpr unsigned long GRAPH_DWELL_MS    = 4000; // 4s per graph view
constexpr unsigned long SUMMARY_DWELL_MS  = 5000; // 5s for summary page
constexpr unsigned long DEBOUNCE_MS         = 200;

enum ViewMode : uint8_t {
  VIEW_SUMMARY = 0,
  VIEW_TEMP = 1,
  VIEW_HUMIDITY = 2,
  VIEW_GAS = 3,
  VIEW_COUNT = 4
};

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
volatile ViewMode activeView = VIEW_SUMMARY;
volatile bool switchRequested = false;
volatile uint64_t lastButtonUs = 0;

hw_timer_t* tickTimer = nullptr;
unsigned long viewShownAtMs = 0;
unsigned long lastSampleTime = 0;

constexpr uint8_t NUM_BARS = 20;
float tempNormHist[NUM_BARS];
float humNormHist[NUM_BARS];
float gasNormHist[NUM_BARS];
uint8_t histCount = 0;

float latestTempC = 25.0f;
float latestHumPct = 0.0f;
int latestGasRaw = 0;
float latestTempPct = 0.0f;
float latestGasPct = 0.0f;

static inline float clamp01(float x) {
  if (x < 0.0f) return 0.0f;
  if (x > 1.0f) return 1.0f;
  return x;
}

static inline unsigned long dwellForView(ViewMode v) {
  return (v == VIEW_SUMMARY) ? SUMMARY_DWELL_MS : GRAPH_DWELL_MS;
}

static inline float computeGasNorm(int raw) {
  float threshold = gasBaselineRaw + GAS_DEADBAND_RAW;
  if ((float)raw <= threshold) {
    return 0.0f;
  }
  return clamp01(((float)raw - threshold) / GAS_ACTIVE_SPAN);
}

// -------- ISRs --------
void IRAM_ATTR onButtonPressISR() {
  uint64_t nowUs = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&stateMux);
  if ((nowUs - lastButtonUs) >= (DEBOUNCE_MS * 1000ULL)) {
    lastButtonUs = nowUs;
    switchRequested = true;
  }
  portEXIT_CRITICAL_ISR(&stateMux);
}

void IRAM_ATTR onTickTimerISR() {
  unsigned long nowMs = (unsigned long)(esp_timer_get_time() / 1000ULL);
  unsigned long dwell = dwellForView(activeView);
  if ((nowMs - viewShownAtMs) >= dwell) {
    portENTER_CRITICAL_ISR(&stateMux);
    switchRequested = true;
    portEXIT_CRITICAL_ISR(&stateMux);
  }
}

// -------- History & Networking --------
void pushSample(float tNorm, float hNorm, float gNorm) {
  if (histCount < NUM_BARS) {
    tempNormHist[histCount] = tNorm;
    humNormHist[histCount]  = hNorm;
    gasNormHist[histCount]  = gNorm;
    histCount++;
    return;
  }
  for (uint8_t i = 1; i < NUM_BARS; i++) {
    tempNormHist[i - 1] = tempNormHist[i];
    humNormHist[i - 1]  = humNormHist[i];
    gasNormHist[i - 1]  = gasNormHist[i];
  }
  tempNormHist[NUM_BARS - 1] = tNorm;
  humNormHist[NUM_BARS - 1]  = hNorm;
  gasNormHist[NUM_BARS - 1]  = gNorm;
}

void handleClients() {
  if (server.hasClient()) {
    WiFiClient incoming = server.available();
    bool placed = false;
    for (uint8_t i = 0; i < MAX_CLIENTS; i++) {
      if (!clients[i] || !clients[i].connected()) {
        if (clients[i]) clients[i].stop();
        clients[i] = incoming;
        placed = true;
        break;
      }
    }
    if (!placed) incoming.stop();
  }

  for (uint8_t i = 0; i < MAX_CLIENTS; i++) {
    if (clients[i] && !clients[i].connected()) {
      clients[i].stop();
    }
  }
}

void calibrateGasBaseline() {
  long sum = 0;
  constexpr int samples = 20;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(MQ135_PIN);
    delay(25);
  }
  float measured = (float)sum / samples;
  if (measured >= 800.0f && measured <= 1600.0f) {
    gasBaselineRaw = measured;
  }
  Serial.printf("Gas baseline: %.1f raw (%.2f V)\n",
                gasBaselineRaw, (gasBaselineRaw / 4095.0f) * 3.3f);
}

// -------- Display Renderers --------
void drawSummaryPage() {
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 2);
  display.print("GAS LEVEL");

  constexpr int16_t barX = 0;
  constexpr int16_t barY = 14;
  constexpr int16_t barW = 68;
  constexpr int16_t barH = 11;
  display.drawRect(barX, barY, barW, barH, SSD1306_WHITE);

  float gNorm = clamp01(latestGasPct / 100.0f);
  int16_t fillW = (int16_t)roundf(gNorm * (barW - 4));
  if (gNorm > 0.001f && fillW < 1) fillW = 1;
  if (fillW > 0) {
    display.fillRect(barX + 2, barY + 2, fillW, barH - 4, SSD1306_WHITE);
  }

  display.setTextSize(3);
  display.setCursor(74, 2);
  display.printf("%2.0f%%", latestGasPct);

  display.setTextSize(1);
  display.setCursor(0, 32);
  display.printf("T: %.1fC  H: %.1f%%", latestTempC, latestHumPct);

  const char* statusStr = "SAFE";
  if (latestGasPct >= 60.0f) {
    statusStr = "HIGH";
  } else if (latestGasPct >= 25.0f) {
    statusStr = "ELEVATED";
  }

  display.setTextSize(2);
  display.setCursor(0, 47);
  display.print(statusStr);
}

void drawSegmentedGraph(ViewMode mode) {
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  const float* bars = nullptr;
  display.setCursor(0, 1);

  if (mode == VIEW_TEMP) {
    bars = tempNormHist;
    display.printf("TEMP %.1fC  %.0f%%", latestTempC, latestTempPct);
  } else if (mode == VIEW_HUMIDITY) {
    bars = humNormHist;
    display.printf("HUMID %.1f%%", latestHumPct);
  } else {
    bars = gasNormHist;
    display.printf("GAS %d  %.0f%%", latestGasRaw, latestGasPct);
  }

  display.drawFastHLine(0, 11, SCREEN_WIDTH, SSD1306_WHITE);

  constexpr int16_t areaTop = 15;
  constexpr int16_t areaHeight = 41;
  constexpr int16_t segHeight = 3;
  constexpr int16_t segGap = 2;
  constexpr int16_t segPitch = segHeight + segGap;
  constexpr int16_t maxSegs = areaHeight / segPitch;

  constexpr int16_t barWidth = 4;
  constexpr int16_t barGap = 2;
  constexpr int16_t barPitch = barWidth + barGap;
  constexpr int16_t startX = 4;

  for (uint8_t i = 0; i < histCount && i < NUM_BARS; i++) {
    float norm = clamp01(bars[i]);
    int16_t activeSegs = (norm > 0.001f) ? (int16_t)roundf(norm * maxSegs) : 0;
    if (norm > 0.001f && activeSegs < 1) activeSegs = 1;

    int16_t x = startX + (int16_t)i * barPitch;
    for (int16_t s = 0; s < activeSegs; s++) {
      int16_t y = (areaTop + areaHeight - segHeight) - (s * segPitch);
      display.fillRect(x, y, barWidth, segHeight, SSD1306_WHITE);
    }
  }
}

void renderScreen(ViewMode mode, unsigned long nowMs) {
  display.clearDisplay();

  if (mode == VIEW_SUMMARY) {
    drawSummaryPage();
  } else {
    drawSegmentedGraph(mode);

    // Show dwell progress bar only on graph views, not on the summary page
    unsigned long dwell = dwellForView(mode);
    unsigned long elapsed = nowMs - viewShownAtMs;
    if (elapsed > dwell) elapsed = dwell;
    uint8_t remW = (uint8_t)(((dwell - elapsed) * SCREEN_WIDTH) / dwell);

    display.drawFastHLine(0, 58, SCREEN_WIDTH, SSD1306_WHITE);
    if (remW > 0) {
      display.fillRect(0, 60, remW, 4, SSD1306_WHITE);
    }
  }

  display.display();
}

void setup() {
  Serial.begin(115200);
  delay(400);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(MQ135_PIN, ADC_11db);
  dht.begin();

  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) {
    Serial.println("[ERROR] SSD1306 not found.");
  }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  server.begin();
  server.setNoDelay(true);

  calibrateGasBaseline();

  unsigned long startMs = millis();
  viewShownAtMs = startMs;
  lastSampleTime = startMs;

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonPressISR, FALLING);

  tickTimer = timerBegin(1000000);
  timerAttachInterrupt(tickTimer, &onTickTimerISR);
  timerAlarm(tickTimer, 500000ULL, true, 0);

  renderScreen(activeView, startMs);
}

void loop() {
  handleClients();
  unsigned long now = millis();

  bool doSwitch = false;
  portENTER_CRITICAL(&stateMux);
  if (switchRequested) {
    switchRequested = false;
    doSwitch = true;
  }
  portEXIT_CRITICAL(&stateMux);

  if (doSwitch) {
    activeView = (ViewMode)((((uint8_t)activeView) + 1) % VIEW_COUNT);
    viewShownAtMs = now;
    renderScreen(activeView, now);
  }

  if (now - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = now;

    int gasRaw = analogRead(MQ135_PIN);
    float hum = dht.readHumidity();
    float tempC = dht.readTemperature();

    if (!isnan(hum) && !isnan(tempC)) {
      float tempNorm = clamp01((tempC - TEMP_BASELINE_C) / TEMP_SPAN_C);
      float humNorm  = clamp01(hum / 100.0f);
      float gasNorm  = computeGasNorm(gasRaw);

      latestTempC   = tempC;
      latestHumPct  = hum;
      latestGasRaw  = gasRaw;
      latestTempPct = tempNorm * 100.0f;
      latestGasPct  = gasNorm * 100.0f;

      pushSample(tempNorm, humNorm, gasNorm);

      float gasVoltage = (gasRaw / 4095.0f) * 3.3f;
      char payload[160];
      snprintf(
        payload,
        sizeof(payload),
        "{\"temp\":%.2f,\"humidity\":%.2f,\"gas_raw\":%d,\"gas_voltage\":%.2f}",
        tempC, hum, gasRaw, gasVoltage
      );

      for (uint8_t i = 0; i < MAX_CLIENTS; i++) {
        if (clients[i] && clients[i].connected()) {
          clients[i].println(payload);
        }
      }

      Serial.println(payload);
      renderScreen(activeView, now);
    } else {
      Serial.println("[WARN] DHT22 read failed.");
    }
  }

  static unsigned long lastBarUpdate = 0;
  if (now - lastBarUpdate >= 150) {
    lastBarUpdate = now;
    renderScreen(activeView, now);
  }
}