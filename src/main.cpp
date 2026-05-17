#include <Arduino.h>
#define USE_DMA_TO_TFT

#include <TFT_eSPI.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include <AsyncTCP.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <DHTesp.h>
#include <Preferences.h>

/// @brief The VCNL4010 sensor object, which will be used to read ambient light and proximity data. It is initialized in the setup() function and used in the loop() function to get sensor events.


/// @brief The TFT_eSPI object, which is used to control the TFT display. It is initialized in the setup() function and used in the loop() function to draw graphics on the display.
TFT_eSPI tft = TFT_eSPI();       // Invoke custom library
TFT_eSprite spr = TFT_eSprite(&tft);  // Declare Sprite object "spr" with pointer to "tft" object

/// @brief The MPU6050 sensor object, which will be used to read accelerometer and gyroscope data. It is initialized in the setup() function and used in the loop() function to get sensor events.
Adafruit_MPU6050 mpu;

/// @brief The DHTesp object, which will be used to read temperature and humidity data from a DHT sensor. It is initialized in the setup() function and used in the loop() function to get sensor events.
DHTesp dht;
Preferences preferences;


AsyncWebServer server(80);
DNSServer dnsServer;

float accelX = 0.0f;
float accelY = 0.0f;
float accelZ = 0.0f;
float accelG = 0.0f;
float carPitchDeg = 0.0f;
float carRollDeg = 0.0f;
float currentTemperature = NAN;
float currentHumidity = NAN;

uint8_t backlightPercent = 50;
uint8_t backlightLevel = 128;
uint8_t angleFilterSamples = 1;
float pitchCalibrationOffsetDeg = 0.0f;
float rollCalibrationOffsetDeg = 0.0f;
bool calibrationEnabled = false;
volatile bool calibrationInProgress = false;
bool littleFsReady = false;

float pitchFilterValues[16] = {0.0f};
float rollFilterValues[16] = {0.0f};
float pitchFilterSum = 0.0f;
float rollFilterSum = 0.0f;
uint8_t angleFilterIndex = 0;
uint8_t angleFilterCount = 0;

const char *AP_SSID = "CaraTool";
const char *AP_PASS = "12345678";
const uint16_t DNS_PORT = 53;
const char *PREFERENCES_NAMESPACE = "caratool";
const char *PREF_BACKLIGHT_PERCENT = "bl_pct";
const char *PREF_ANGLE_FILTER_SAMPLES = "flt_smp";
const char *PREF_CALIBRATION_ENABLED = "cal_en";
const char *PREF_PITCH_OFFSET = "pit_off";
const char *PREF_ROLL_OFFSET = "rol_off";
const uint8_t CALIBRATION_SAMPLES = 24;


uint8_t percentToPwm(uint8_t percent) {
  return static_cast<uint8_t>((static_cast<uint16_t>(percent) * 255U + 50U) / 100U);
}

uint8_t normalizeAngleFilterSamples(uint8_t samples) {
  switch (samples) {
    case 1:
    case 2:
    case 4:
    case 8:
    case 16:
      return samples;
    default:
      return 1;
  }
}

void resetAngleFilterState() {
  for (size_t i = 0; i < 16; ++i) {
    pitchFilterValues[i] = 0.0f;
    rollFilterValues[i] = 0.0f;
  }
  pitchFilterSum = 0.0f;
  rollFilterSum = 0.0f;
  angleFilterIndex = 0;
  angleFilterCount = 0;
}

void setAngleFilterSamples(uint8_t samples, bool persist = false) {
  const uint8_t clampedSamples = normalizeAngleFilterSamples(samples);

  if (persist && clampedSamples != angleFilterSamples) {
    preferences.putUChar(PREF_ANGLE_FILTER_SAMPLES, clampedSamples);
  }

  angleFilterSamples = clampedSamples;
  resetAngleFilterState();
}

void updateAngleFilter(float pitchDeg, float rollDeg, float &filteredPitchDeg, float &filteredRollDeg) {
  const uint8_t slot = angleFilterIndex;

  if (angleFilterCount == angleFilterSamples) {
    pitchFilterSum -= pitchFilterValues[slot];
    rollFilterSum -= rollFilterValues[slot];
  } else {
    angleFilterCount++;
  }

  pitchFilterValues[slot] = pitchDeg;
  rollFilterValues[slot] = rollDeg;
  pitchFilterSum += pitchDeg;
  rollFilterSum += rollDeg;

  angleFilterIndex = static_cast<uint8_t>((angleFilterIndex + 1U) % angleFilterSamples);
  filteredPitchDeg = pitchFilterSum / angleFilterCount;
  filteredRollDeg = rollFilterSum / angleFilterCount;
}


void setBacklighting(uint8_t brightness) {
  backlightLevel = brightness;
  analogWrite(TFT_BL, brightness);
}

void setBacklightingPercent(uint8_t percent, bool persist = false) {
  const uint8_t clampedPercent = static_cast<uint8_t>(constrain(static_cast<int>(percent), 0, 100));

  if (persist && clampedPercent != backlightPercent) {
    preferences.putUChar(PREF_BACKLIGHT_PERCENT, clampedPercent);
  }

  backlightPercent = clampedPercent;
  setBacklighting(percentToPwm(backlightPercent));
}

bool initPreferences() {
  if (!preferences.begin(PREFERENCES_NAMESPACE, false)) {
    Serial.println("Preferences init failed");
    return false;
  }

  backlightPercent = preferences.getUChar(PREF_BACKLIGHT_PERCENT, backlightPercent);
  angleFilterSamples = normalizeAngleFilterSamples(preferences.getUChar(PREF_ANGLE_FILTER_SAMPLES, angleFilterSamples));
  calibrationEnabled = preferences.getBool(PREF_CALIBRATION_ENABLED, false);
  pitchCalibrationOffsetDeg = calibrationEnabled ? preferences.getFloat(PREF_PITCH_OFFSET, 0.0f) : 0.0f;
  rollCalibrationOffsetDeg = calibrationEnabled ? preferences.getFloat(PREF_ROLL_OFFSET, 0.0f) : 0.0f;
  return true;
}

void resetCalibration(bool persist = false) {
  pitchCalibrationOffsetDeg = 0.0f;
  rollCalibrationOffsetDeg = 0.0f;
  calibrationEnabled = false;
  resetAngleFilterState();

  if (persist) {
    preferences.putBool(PREF_CALIBRATION_ENABLED, false);
    preferences.putFloat(PREF_PITCH_OFFSET, 0.0f);
    preferences.putFloat(PREF_ROLL_OFFSET, 0.0f);
  }
}

static void computeRawAnglesDeg(float x, float y, float z, float &pitchDeg, float &rollDeg) {
  pitchDeg = atan2(-x, sqrt(y * y + z * z)) * 180.0f / PI;
  rollDeg = -atan2(y, z) * 180.0f / PI;
}

bool calibrateAccelerometer(uint8_t sampleCount = CALIBRATION_SAMPLES) {
  if (sampleCount < 20) {
    sampleCount = 20;
  }

  calibrationInProgress = true;

  float pitchSum = 0.0f;
  float rollSum = 0.0f;

  for (uint8_t i = 0; i < sampleCount; ++i) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    float samplePitch = 0.0f;
    float sampleRoll = 0.0f;
    computeRawAnglesDeg(a.acceleration.x, a.acceleration.y, a.acceleration.z, samplePitch, sampleRoll);

    pitchSum += samplePitch;
    rollSum += sampleRoll;
    delay(20);
  }

  pitchCalibrationOffsetDeg = pitchSum / sampleCount;
  rollCalibrationOffsetDeg = rollSum / sampleCount;
  calibrationEnabled = true;
  resetAngleFilterState();

  preferences.putBool(PREF_CALIBRATION_ENABLED, true);
  preferences.putFloat(PREF_PITCH_OFFSET, pitchCalibrationOffsetDeg);
  preferences.putFloat(PREF_ROLL_OFFSET, rollCalibrationOffsetDeg);

  calibrationInProgress = false;
  return true;
}

/// @brief Initializes the TFT display by calling the init() method of the TFT_eSPI object, setting the rotation, filling the screen with black, and configuring the text color and size. It also creates a sprite object with specific dimensions and color depth, fills it with black, and sets the text color and size for the sprite. Finally, it turns on the backlight of the display and prints a message indicating that the TFT display has been initialized. The function returns true to indicate successful initialization.
/// @return true if the display is initialized successfully, false otherwise
bool initDsiplay() {
  tft.begin();
  tft.setRotation(3);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_SKYBLUE, TFT_BLACK);
  tft.setTextSize(2);
  tft.setCursor(0, 0);
  tft.println("Display initilized!");

  spr.createSprite(300, 150);
  spr.setColorDepth(16);
  spr.fillSprite(TFT_BLACK);
  spr.setTextColor(TFT_WHITE);
  spr.setTextSize(1);
  spr.setCursor(0, 0);

//  digitalWrite(TFT_BL, HIGH); // Set backlight on
  setBacklightingPercent(backlightPercent);
  return true;
}

/// @brief Initialize the MPU6050 sensor by calling the begin() method and checking if it returns true. If the initialization fails, it prints an error message on both the TFT display and the serial monitor, and returns false. If the initialization is successful, it sets the accelerometer range to 16G and the cycle rate to 1.25 Hz, and prints a success message on both the TFT display and the serial monitor before returning true.
/// @return true if the sensor is initialized successfully, false otherwise
bool initMpu() {
  if (!mpu.begin()) {
    tft.println("Sensor init failed");
    Serial.println("MPU6050 Sensor init failed");
    return false;
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setCycleRate(MPU6050_CYCLE_1_25_HZ);
  return true;
}




bool initDht() {
  dht.setup(25, DHTesp::DHT22); // Connect DHT sensor to GPIO 4
  delay(1000); // Wait for sensor to stabilize
  if (dht.getStatus() != DHTesp::ERROR_NONE) {
    Serial.println("DHT sensor initialization failed");
    tft.println("DHT sensor init failed");
    return false;
  }
  return true;
}

bool initFileSystem() {
  littleFsReady = LittleFS.begin(false);

  if (!littleFsReady) {
    Serial.println("LittleFS mount failed - upload filesystem image via: pio run -t uploadfs");
    tft.println("LittleFS mount failed");
    tft.println("Run: uploadfs");
    return false;
  }

  if (!LittleFS.exists("/index.html")) {
    Serial.println("LittleFS mounted, but /index.html is missing");
    tft.println("Upload data/index.html");
    return false;
  }

  Serial.println("LittleFS ready");
  return true;
}

void initWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);

  IPAddress ip = WiFi.softAPIP();
  dnsServer.start(DNS_PORT, "*", ip);

  Serial.print("Web UI: http://");
  Serial.println(ip);
  tft.println("Web UI ready");
  tft.print("http://");
  tft.println(ip);

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (littleFsReady && LittleFS.exists("/index.html")) {
      request->send(LittleFS, "/index.html", "text/html");
      return;
    }

    request->send(200, "text/html",
      "<!doctype html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
      "<title>CaraTool</title><style>body{font-family:sans-serif;margin:2rem;line-height:1.4}code{background:#eee;padding:.2rem .4rem;border-radius:.25rem}</style></head><body>"
      "<h2>Web UI not available yet</h2>"
      "<p>LittleFS mounted failed or <code>/index.html</code> is missing.</p>"
      "<p>Upload filesystem image from the project root:</p>"
      "<pre>platformio run --target uploadfs</pre>"
      "</body></html>");
  });

  server.on("/api/accel", HTTP_GET, [](AsyncWebServerRequest *request) {
    char json[256];
    snprintf(json, sizeof(json),
             "{\"temperature\":%.3f,\"humidity\":%.3f,\"pitch\":%.3f,\"roll\":%.3f,\"x\":%.3f,\"y\":%.3f,\"z\":%.3f,\"g\":%.3f}",
             currentTemperature, currentHumidity, carPitchDeg, carRollDeg, accelX, accelY, accelZ, accelG);
    request->send(200, "application/json", json);
  });

  server.on("/api/backlight", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (request->hasParam("percent")) {
      int p = request->getParam("percent")->value().toInt();
      p = constrain(p, 0, 100);
      setBacklightingPercent(static_cast<uint8_t>(p), true);
    } else if (request->hasParam("value")) {
      int v = request->getParam("value")->value().toInt();
      v = constrain(v, 0, 255);
      setBacklighting(static_cast<uint8_t>(v));
      backlightPercent = static_cast<uint8_t>((static_cast<uint16_t>(backlightLevel) * 100U + 127U) / 255U);
      preferences.putUChar(PREF_BACKLIGHT_PERCENT, backlightPercent);
    }
    char json[64];
    snprintf(json, sizeof(json), "{\"percent\":%u,\"value\":%u}", backlightPercent, backlightLevel);
    request->send(200, "application/json", json);
  });

  server.on("/api/angle-filter", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (request->hasParam("samples")) {
      int samples = request->getParam("samples")->value().toInt();
      setAngleFilterSamples(static_cast<uint8_t>(samples), true);
    }

    char json[48];
    snprintf(json, sizeof(json), "{\"samples\":%u}", angleFilterSamples);
    request->send(200, "application/json", json);
  });

  server.on("/api/calibration", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (request->hasParam("action")) {
      String action = request->getParam("action")->value();
      if (action == "calibrate") {
        calibrateAccelerometer(CALIBRATION_SAMPLES);
      } else if (action == "reset") {
        resetCalibration(true);
      }
    }

    char json[192];
    snprintf(json, sizeof(json),
             "{\"enabled\":%s,\"pitchOffset\":%.3f,\"rollOffset\":%.3f,\"samples\":%u,\"busy\":%s}",
             calibrationEnabled ? "true" : "false",
             pitchCalibrationOffsetDeg,
             rollCalibrationOffsetDeg,
             CALIBRATION_SAMPLES,
             calibrationInProgress ? "true" : "false");
    request->send(200, "application/json", json);
  });

  // Common captive-portal probe endpoints across Android, iOS/macOS and Windows.
  server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.on("/gen_204", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.on("/library/test/success.html", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.on("/ncsi.txt", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->redirect("/");
  });
  server.onNotFound([](AsyncWebServerRequest *request) {
    if (littleFsReady && LittleFS.exists("/index.html")) {
      request->redirect("/");
      return;
    }
    request->send(404, "text/plain", "Not found");
  });

  server.begin();
}



void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  while(!Serial) {
    delay(1);
  }
  Serial.println("Hello, world!");

  initPreferences();

  /// @brief Initializes the TFT display by calling the initDsiplay() function, which sets up the display parameters and turns on the backlight. It also initializes the MPU6050 sensor and checks if it is connected properly. If the sensor initialization fails, it prints an error message on both the TFT display and the serial monitor, and enters an infinite loop to halt further execution. If the sensor is initialized successfully, it sets the accelerometer range and cycle rate, and prints a success message on both the TFT display and the serial monitor. Finally, it initializes the VCNL4010 sensor and checks if it is connected properly, printing appropriate messages based on the initialization result.
  initDsiplay();
    Serial.println("Initialized TFT display...");
  tft.println("TFT Display initialized!");
  delay(500);


 
  initMpu();
  Serial.println("MPU6050 Sensor initilized!");
  tft.println("MPU6050 Sensor initilized!");
  delay(500);

  initDht();
  Serial.println("DHT Sensor initilized!");
  tft.println("DHT Sensor initilized!");
  delay(500);

  littleFsReady = initFileSystem();
  delay(200);

  initWebServer();
  delay(1000);

  tft.fillScreen(TFT_BLACK);
  tft.setCursor(0, 0);

}

static float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

void drawLevelGauge(int x, int y, int w, int h, float angleDeg) {
  const float maxAngleDeg = 15.0f;
  const float normalized = clampFloat(angleDeg / maxAngleDeg, -1.0f, 1.0f);
  const int centerX = x + (w / 2);
  const int innerY = y + 3;
  const int innerH = h - 6;
  const int maxHalfWidth = (w / 2) - 4;
  const int fillWidth = static_cast<int>(fabsf(normalized) * maxHalfWidth);
  const int badgeRadius = (h / 2) - 4;
  const int badgeX = centerX + static_cast<int>(normalized * (maxHalfWidth - badgeRadius));
  const int badgeY = y + (h / 2);

  spr.fillRoundRect(x, y, w, h, h / 2, TFT_DARKGREY);
  spr.drawRoundRect(x, y, w, h, h / 2, TFT_LIGHTGREY);
  spr.drawFastVLine(centerX, innerY, innerH, TFT_WHITE);

  if (normalized > 0.0f && fillWidth > 0) {
    spr.fillRect(centerX, innerY, fillWidth, innerH, TFT_ORANGE);
  } else if (normalized < 0.0f && fillWidth > 0) {
    spr.fillRect(centerX - fillWidth, innerY, fillWidth, innerH, TFT_GREEN);
  }

  spr.fillCircle(badgeX, badgeY, badgeRadius, TFT_WHITE);
  spr.drawCircle(badgeX, badgeY, badgeRadius, TFT_BLACK);
}

void handleDht() {
  static unsigned long lastDhtReadMs = 0;
  const unsigned long now = millis();
  const unsigned long minSamplingPeriod = dht.getMinimumSamplingPeriod();

  if (now - lastDhtReadMs < minSamplingPeriod) {
    return;
  }

  lastDhtReadMs = now;

  TempAndHumidity data = dht.getTempAndHumidity();
  currentTemperature = data.temperature;
  currentHumidity = data.humidity;
  Serial.printf("Temperature: %.1f °C, Humidity: %.1f %%\n", data.temperature, data.humidity);
}

void handleAcceleration() {
  if (calibrationInProgress) {
    return;
  }

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  accelX = a.acceleration.x;
  accelY = a.acceleration.y;
  accelZ = a.acceleration.z;

  float abs_accel = sqrt(a.acceleration.x * a.acceleration.x + a.acceleration.y * a.acceleration.y + a.acceleration.z * a.acceleration.z);
  if (abs_accel < 0.001f) {
    abs_accel = 0.001f;
  }

  accelG = abs_accel / 9.81f;

  float rawPitchDeg = 0.0f;
  float rawRollDeg = 0.0f;
  computeRawAnglesDeg(accelX, accelY, accelZ, rawPitchDeg, rawRollDeg);

  if (calibrationEnabled) {
    rawPitchDeg -= pitchCalibrationOffsetDeg;
    rawRollDeg -= rollCalibrationOffsetDeg;
  }

  updateAngleFilter(rawPitchDeg, rawRollDeg, carPitchDeg, carRollDeg);

  spr.fillSprite(TFT_BLACK);
  spr.drawRoundRect(0, 0, 300, 150, 8, TFT_DARKCYAN);

  char textBuf[24];

  spr.setTextSize(1);
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.setCursor(8, 6);
  spr.print("Temp");
  spr.setCursor(220, 6);
  spr.print("Humidity");

  spr.setTextSize(2);
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  spr.setCursor(8, 20);
  if (isnan(currentTemperature)) {
    spr.print("--.- C");
  } else {
    snprintf(textBuf, sizeof(textBuf), "%.1f C", currentTemperature);
    spr.print(textBuf);
  }

  spr.setCursor(190, 20);
  if (isnan(currentHumidity)) {
    spr.print("--.- %");
  } else {
    snprintf(textBuf, sizeof(textBuf), "%.1f %%", currentHumidity);
    spr.print(textBuf);
  }

  const int panelY = 58;
  const int panelW = 136;
  const int gaugeW = panelW - 8;
  const int gaugeH = 28;

  spr.setTextSize(1);
  spr.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  spr.setCursor(8, panelY);
  spr.print("Pitch");
  spr.setCursor(156, panelY);
  spr.print("Roll");

  spr.setTextSize(2);
  spr.setTextColor(TFT_WHITE, TFT_BLACK);
  snprintf(textBuf, sizeof(textBuf), "%+.1f", carPitchDeg);
  spr.setCursor(8, panelY + 12);
  spr.print(textBuf);
  spr.print(" deg");

  snprintf(textBuf, sizeof(textBuf), "%+.1f", carRollDeg);
  spr.setCursor(156, panelY + 12);
  spr.print(textBuf);
  spr.print(" deg");

  drawLevelGauge(8, panelY + 36, gaugeW, gaugeH, carPitchDeg);
  drawLevelGauge(156, panelY + 36, gaugeW, gaugeH, carRollDeg);

  spr.setTextSize(1);
  spr.setTextColor(TFT_DARKGREY, TFT_BLACK);
  int bottomX = 8;

  if (angleFilterSamples > 1) {
    snprintf(textBuf, sizeof(textBuf), "F:%u", angleFilterSamples);
    spr.setCursor(bottomX, 138);
    spr.print(textBuf);
    bottomX += 40;
  }

  if (calibrationEnabled) {
    spr.setCursor(bottomX, 138);
    spr.print("CAL");
  }

  spr.pushSprite(0, 0);
}



void loop() {
  dnsServer.processNextRequest();

  handleDht();
  handleAcceleration();


  delay(20);
}
