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
constexpr float TEMP_SPAN_C       = 15.0f;  // 25C -> 0%, 40C -> 100%

// ~0.90V on 12-bit 3.3V ADC is ~1117; allow up to ~0.95V (~1179) as normal fluctuation
constexpr float GAS_DEADBAND_RAW  = 60.0f;  // ~0.05V fluctuation ignored above baseline
constexpr float GAS_ACTIVE_SPAN   = 500.0f; // Span above threshold for visible 0..100% rise

float gasBaselineRaw = 1117.0f;

// -------- Timing & State --------
constexpr unsigned long SAMPLE_INTERVAL_MS = 2000;
constexpr unsigned long SWITCH_INTERVAL_MS = 4000;
constexpr unsigned long DEBOUNCE_MS        = 200;

enum GraphMode : uint8_t {
  GRAPH_TEMP = 0,
  GRAPH_HUMIDITY = 1,
  GRAPH_GAS = 2,
  GRAPH_COUNT = 3
};

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
volatile GraphMode activeGraph = GRAPH_TEMP;
volatile bool switchRequested = false;
volatile uint64_t lastButtonUs = 0;

hw_timer_t* switchTimer = nullptr;
unsigned long graphShownAtMs = 0;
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

// Compute moderated gas rise above baseline + deadband:
// Fluctuations around 0.90V..0.94V (or lower) stay at 0.0f; higher values rise smoothly.
static inline float computeGasNorm(int raw) {
  float threshold = gasBaselineRaw + GAS_DEADBAND_RAW;
  if ((float)raw <= threshold) {
    return 0.0f;
  }
  return clamp01(((float)raw - threshold) / GAS_ACTIVE_SPAN);
}

void IRAM_ATTR onButtonPressISR() {
  uint64_t nowUs = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&stateMux);
  if ((nowUs - lastButtonUs) >= (DEBOUNCE_MS * 1000ULL)) {
    lastButtonUs = nowUs;
    switchRequested = true;
  }
  portEXIT_CRITICAL_ISR(&stateMux);
}

void IRAM_ATTR onSwitchTimerISR() {
  portENTER_CRITICAL_ISR(&stateMux);
  switchRequested = true;
  portEXIT_CRITICAL_ISR(&stateMux);
}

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
  // Sanity guard: if pin is floating/weird at boot, keep ~1117 (~0.90V)
  if (measured >= 800.0f && measured <= 1600.0f) {
    gasBaselineRaw = measured;
  }
  Serial.printf("Gas baseline: %.1f raw (%.2f V) | Deadband: +%.0f raw\n",
                gasBaselineRaw, (gasBaselineRaw / 4095.0f) * 3.3f, GAS_DEADBAND_RAW);
}

void drawSegmentedGraph(GraphMode mode, unsigned long nowMs) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  const float* bars = nullptr;
  display.setCursor(0, 1);

  if (mode == GRAPH_TEMP) {
    bars = tempNormHist;
    display.printf("TEMP %.1fC  %.0f%%", latestTempC, latestTempPct);
  } else if (mode == GRAPH_HUMIDITY) {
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
    // Only draw bar segments if moderated value is actually above 0
    int16_t activeSegs = (norm > 0.001f) ? (int16_t)roundf(norm * maxSegs) : 0;
    if (norm > 0.001f && activeSegs < 1) activeSegs = 1;

    int16_t x = startX + (int16_t)i * barPitch;
    for (int16_t s = 0; s < activeSegs; s++) {
      int16_t y = (areaTop + areaHeight - segHeight) - (s * segPitch);
      display.fillRect(x, y, barWidth, segHeight, SSD1306_WHITE);
    }
  }

  unsigned long elapsed = nowMs - graphShownAtMs;
  if (elapsed > SWITCH_INTERVAL_MS) elapsed = SWITCH_INTERVAL_MS;
  uint8_t remW = (uint8_t)(((SWITCH_INTERVAL_MS - elapsed) * SCREEN_WIDTH) / SWITCH_INTERVAL_MS);
  display.drawFastHLine(0, 58, SCREEN_WIDTH, SSD1306_WHITE);
  if (remW > 0) {
    display.fillRect(0, 60, remW, 4, SSD1306_WHITE);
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
  graphShownAtMs = startMs;
  lastSampleTime = startMs;

  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButtonPressISR, FALLING);

  switchTimer = timerBegin(1000000);
  timerAttachInterrupt(switchTimer, &onSwitchTimerISR);
  timerAlarm(switchTimer, SWITCH_INTERVAL_MS * 1000ULL, true, 0);

  drawSegmentedGraph(activeGraph, startMs);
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
    activeGraph = (GraphMode)((((uint8_t)activeGraph) + 1) % GRAPH_COUNT);
    graphShownAtMs = now;
    drawSegmentedGraph(activeGraph, now);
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
      drawSegmentedGraph(activeGraph, now);
    } else {
      Serial.println("[WARN] DHT22 read failed.");
    }
  }

  static unsigned long lastBarUpdate = 0;
  if (now - lastBarUpdate >= 150) {
    lastBarUpdate = now;
    drawSegmentedGraph(activeGraph, now);
  }
}