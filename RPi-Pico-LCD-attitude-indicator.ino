/*
 * Raspberry Pi Pico (RP2040) + GC9A01 + TM1637 + DS1302 RTC
 * TFT_eSPI + RP2040 DMA
 *
 * Demo mode: smooth, deterministic flight path with gradual banks and pitch changes.
 * No MPU6050 or extra wiring required yet.
 *
 * Keep tata_gif.h in this sketch folder.
 * attitude_layers.h contains pixel layers extracted from the original
 * Artificial Horizon reference image. Only the inner disc is transformed.
 */

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <TM1637Display.h>
#include <ThreeWire.h>
#include <RtcDS1302.h>
#include <AnimatedGIF.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_AHRS_Mahony.h>
#include "tata_gif.h"
#include "attitude_layers_optimized.h"

Adafruit_MPU6050 mpu;
Adafruit_Mahony ahrs;

constexpr uint8_t MPU_SDA = 0;
constexpr uint8_t MPU_SCL = 1;
constexpr uint8_t MPU_ADDRESS = 0x68;

constexpr uint32_t SENSOR_INTERVAL_US = 10000; // 100 Hz

float gyroBiasX = 0;
float gyroBiasY = 0;
float gyroBiasZ = 0;

float currentRoll = 0;
float currentPitch = 0;

// Keep polling cadence separate from the timestamp of the last valid sensor sample.
uint32_t lastSensorPollUs = 0;
uint32_t lastSensorSampleUs = 0;

constexpr uint8_t CALIB_BUTTON = 16; // GP16 -> momentary button -> GND
float rollZero = 0.0f;
float pitchZero = 0.0f;
bool lastButtonReading = HIGH;
bool stableButtonState = HIGH;
uint32_t buttonDebounceTime = 0;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 40;

constexpr int8_t TM1637_CLK = 14;
constexpr int8_t TM1637_DIO = 15;
constexpr int8_t RTC_DAT = 5;
constexpr int8_t RTC_CLK = 6;
constexpr int8_t RTC_CE  = 4;

constexpr int16_t SCREEN_WIDTH = 240;
constexpr int16_t SCREEN_HEIGHT = 240;
constexpr int16_t DIAL_CX = 120;
constexpr int16_t DIAL_CY = 120;
constexpr int16_t DIAL_RADIUS = 106;
constexpr uint32_t SPLASH_DURATION_MS = 5000;
constexpr uint32_t FRAME_INTERVAL_MS = 15; // target 40 FPS; actual rate depends on render time

TFT_eSPI tft;
TM1637Display clockDisplay(TM1637_CLK, TM1637_DIO);
ThreeWire rtcWire(RTC_DAT, RTC_CLK, RTC_CE);
RtcDS1302<ThreeWire> rtc(rtcWire);
AnimatedGIF gif;

static uint16_t frameBuffer[SCREEN_WIDTH * SCREEN_HEIGHT];
static constexpr int32_t FP_SHIFT = 14;
static constexpr int32_t FP_ONE = 1 << FP_SHIFT;
static constexpr int32_t UV_SHIFT = 8;
static constexpr int32_t UV_ONE = 1 << UV_SHIFT;
static uint16_t gifLineBuffer[SCREEN_WIDTH];

bool dmaReady = false;
uint32_t lastClockUpdate = 0;
uint32_t lastFrameUpdate = 0;

constexpr uint16_t COLOR_BLACK = 0x0000;

// Fixed-point bilinear sampler. Coordinates are Q8.8; interpolation uses
// integer arithmetic and preserves bilinear filtering quality.
static inline uint8_t lerp8(uint8_t a, uint8_t b, uint16_t f) {
  return (uint8_t)(((uint32_t)a * (256u - f) + (uint32_t)b * f + 128u) >> 8);
}

static inline uint16_t sampleAttitudeBitmapQ8(int32_t xQ8, int32_t yQ8) {
  if (xQ8 < 0 || yQ8 < 0 || xQ8 >= (239 << 8) || yQ8 >= (239 << 8)) return COLOR_BLACK;
  const uint16_t x0 = (uint16_t)(xQ8 >> 8);
  const uint16_t y0 = (uint16_t)(yQ8 >> 8);
  const uint16_t fx = (uint16_t)(xQ8 & 0xFF);
  const uint16_t fy = (uint16_t)(yQ8 & 0xFF);
  const uint32_t i0 = (uint32_t)y0 * SCREEN_WIDTH + x0;
  const uint32_t i1 = i0 + SCREEN_WIDTH;
  const uint16_t p00 = attitudeMovingBitmap[i0];
  const uint16_t p10 = attitudeMovingBitmap[i0 + 1];
  const uint16_t p01 = attitudeMovingBitmap[i1];
  const uint16_t p11 = attitudeMovingBitmap[i1 + 1];

  const uint8_t r0 = lerp8((p00 >> 11) & 31, (p10 >> 11) & 31, fx);
  const uint8_t r1 = lerp8((p01 >> 11) & 31, (p11 >> 11) & 31, fx);
  const uint8_t g0 = lerp8((p00 >> 5) & 63, (p10 >> 5) & 63, fx);
  const uint8_t g1 = lerp8((p01 >> 5) & 63, (p11 >> 5) & 63, fx);
  const uint8_t b0 = lerp8(p00 & 31, p10 & 31, fx);
  const uint8_t b1 = lerp8(p01 & 31, p11 & 31, fx);

  const uint8_t r = lerp8(r0, r1, fy);
  const uint8_t g = lerp8(g0, g1, fy);
  const uint8_t b = lerp8(b0, b1, fy);
  return ((uint16_t)r << 11) | ((uint16_t)g << 5) | b;
}

// Blend only antialiased edge pixels. Fully opaque pixels are direct copies.
static inline uint16_t blend565Edge(uint16_t fg, uint16_t bg, uint8_t alpha) {
  const uint16_t inv = 255u - alpha;
  const uint32_t r = (((fg >> 11) & 31u) * alpha + ((bg >> 11) & 31u) * inv + 127u) / 255u;
  const uint32_t g = (((fg >> 5) & 63u) * alpha + ((bg >> 5) & 63u) * inv + 127u) / 255u;
  const uint32_t b = ((fg & 31u) * alpha + (bg & 31u) * inv + 127u) / 255u;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

void renderAttitudeFrame(float rollDeg, float pitchDeg) {
  // Copy the unchanged static background; the fixed overlay is applied sparsely below.
  memcpy(frameBuffer, attitudeBaseBitmap, sizeof(frameBuffer));

  // Compute trigonometry once per frame, then use Q14 fixed-point transforms.
  // Trigonometry is precomputed at 0.1-degree resolution (Q14).
  float boundedRoll = rollDeg;
  while (boundedRoll < -180.0f) boundedRoll += 360.0f;
  while (boundedRoll >= 180.0f) boundedRoll -= 360.0f;
  uint16_t angleIndex = (uint16_t)lroundf((boundedRoll + 180.0f) * 10.0f);
  if (angleIndex >= 3600) angleIndex = 0;
  const int32_t csQ14 = attitudeCosQ14[angleIndex];
  const int32_t snQ14 = attitudeSinQ14[angleIndex];
  const int32_t pitchQ8 = (int32_t)lroundf(pitchDeg * 2.45f * UV_ONE);
  const int32_t centerQ8 = DIAL_CX << UV_SHIFT;

  for (int16_t y = 0; y < SCREEN_HEIGHT; ++y) {
    const int16_t xStart = attitudeRowStart[y];
    const int16_t xEnd = attitudeRowEnd[y];
    if (xStart == xEnd) continue;

    const int32_t dy = y - DIAL_CY;
    const int32_t dySn = dy * snQ14;
    const int32_t dyCs = dy * csQ14;
    uint32_t index = (uint32_t)y * SCREEN_WIDTH + xStart;

    for (int16_t x = xStart; x < xEnd; ++x, ++index) {
      const uint8_t alpha = attitudeInnerMask[index];
      if (alpha == 0) continue;

      const int32_t dx = x - DIAL_CX;
      const int32_t sourceXQ8 = centerQ8 + ((dx * csQ14 + dySn) >> 6);
      const int32_t sourceYQ8 = centerQ8 + ((-dx * snQ14 + dyCs) >> 6) + pitchQ8;
      const uint16_t movingPixel = sampleAttitudeBitmapQ8(sourceXQ8, sourceYQ8);

      if (alpha == 255) {
        frameBuffer[index] = movingPixel;
      } else {
        frameBuffer[index] = blend565Edge(movingPixel, frameBuffer[index], alpha);
      }
    }
  }

  // Sparse fixed overlay is drawn last; only its 2,274 non-transparent pixels are visited.
  for (uint16_t i = 0; i < sizeof(attitudeOverlayIndex) / sizeof(attitudeOverlayIndex[0]); ++i) {
    const uint16_t index = attitudeOverlayIndex[i];
    const uint8_t alpha = attitudeOverlayAlpha[i];
    const uint16_t color = attitudeOverlayBitmap[i];
    if (alpha == 255) frameBuffer[index] = color;
    else frameBuffer[index] = blend565Edge(color, frameBuffer[index], alpha);
  }

  if (dmaReady) {
    tft.startWrite();
    tft.pushImageDMA(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, frameBuffer);
    tft.dmaWait();
    tft.endWrite();
  } else {
    tft.pushImage(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, frameBuffer);
  }
}

void GIFDraw(GIFDRAW *pDraw) {
  const int16_t x = pDraw->iX;
  const int16_t y = pDraw->iY + pDraw->y;
  int16_t w = pDraw->iWidth;

  if (y < 0 || y >= SCREEN_HEIGHT || x >= SCREEN_WIDTH || x + w <= 0) return;

  int16_t sourceOffset = 0;
  if (x < 0) {
    sourceOffset = -x;
    w -= sourceOffset;
  }
  if (x + sourceOffset + w > SCREEN_WIDTH) {
    w = SCREEN_WIDTH - (x + sourceOffset);
  }
  if (w <= 0) return;

  uint8_t *pixels = pDraw->pPixels + sourceOffset;
  uint16_t *palette = pDraw->pPalette;

  for (int16_t i = 0; i < w; ++i) {
    const uint8_t index = pixels[i];
    gifLineBuffer[i] = (pDraw->ucHasTransparency && index == pDraw->ucTransparent)
      ? COLOR_BLACK : palette[index];
  }
  tft.pushImage(x + sourceOffset, y, w, 1, gifLineBuffer);
}

void playTataSplash() {
  const uint32_t start = millis();
  gif.begin(GIF_PALETTE_RGB565_LE);

  while (millis() - start < SPLASH_DURATION_MS) {
    if (!gif.open((uint8_t *)tataGif, tataGifSize, GIFDraw)) {
      Serial.println("Could not open TATA GIF.");
      break;
    }
    while (millis() - start < SPLASH_DURATION_MS && gif.playFrame(true, nullptr)) {
      // GIF timing is handled by AnimatedGIF.
    }
    gif.close();
  }
  gif.close();
}

void updateClockDisplay() {
  if (!rtc.IsDateTimeValid()) {
    const uint8_t errorSegments[] = { SEG_G, SEG_G, SEG_G, SEG_G };
    clockDisplay.setSegments(errorSegments);
    return;
  }

  const RtcDateTime now = rtc.GetDateTime();
  const uint16_t hhmm = (now.Hour() * 100) + now.Minute();
  const uint8_t colon = (now.Second() % 2 == 0) ? 0b01000000 : 0;
  clockDisplay.showNumberDecEx(hhmm, colon, true);
}

bool readMPU6050(float &roll, float &pitch) {
  sensors_event_t accel, gyro, temp;

  if (!mpu.getEvent(&accel, &gyro, &temp)) {
    return false;
  }

  const uint32_t now = micros();
  const float dt = (now - lastSensorSampleUs) / 1000000.0f;
  lastSensorSampleUs = now;

  if (dt <= 0.0f || dt > 0.1f) {
    return false;
  }

  constexpr float RAD_TO_DEG_FACTOR = 57.2957795f;
  const float gx = (gyro.gyro.x - gyroBiasX) * RAD_TO_DEG_FACTOR;
  const float gy = (gyro.gyro.y - gyroBiasY) * RAD_TO_DEG_FACTOR;
  const float gz = (gyro.gyro.z - gyroBiasZ) * RAD_TO_DEG_FACTOR;

  ahrs.updateIMU(
    gx, gy, gz,
    accel.acceleration.x,
    accel.acceleration.y,
    accel.acceleration.z,
    dt
  );

  // Keep the established display direction, then subtract the captured level reference.
  roll = -(ahrs.getRoll() - rollZero);
  pitch = ahrs.getPitch() - pitchZero;
  return true;
}

bool beginMPU6050() {
  Wire.setSDA(MPU_SDA);
  Wire.setSCL(MPU_SCL);
  Wire.begin();
  Wire.setClock(400000);

  if (!mpu.begin(MPU_ADDRESS, &Wire)) {
    Serial.println("MPU6050 not found!");
    return false;
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  return true;
}

void calibrateGyroscope() {
  const int samples = 500;

  double sumX = 0;
  double sumY = 0;
  double sumZ = 0;

  sensors_event_t accel, gyro, temp;

  Serial.println("Calibrating MPU6050. Keep still!");

  for (int i = 0; i < samples; i++) {
    mpu.getEvent(&accel, &gyro, &temp);

    sumX += gyro.gyro.x;
    sumY += gyro.gyro.y;
    sumZ += gyro.gyro.z;

    delay(5);
  }

  gyroBiasX = sumX / samples;
  gyroBiasY = sumY / samples;
  gyroBiasZ = sumZ / samples;

  Serial.println("Gyro calibration complete");
}

// Reset the AHRS, allow it to settle while stationary, then capture the current
// orientation as the display's zero reference.
void calibrateAndZero() {
  Serial.println("Keep the vehicle still and level: calibrating gyro + zeroing...");
  currentRoll = 0.0f;
  currentPitch = 0.0f;

  calibrateGyroscope();
  ahrs.begin(100.0f);

  constexpr uint16_t ZERO_SAMPLES = 150;
  double rollSum = 0.0;
  double pitchSum = 0.0;
  uint16_t validSamples = 0;
  lastSensorSampleUs = micros();

  for (uint16_t i = 0; i < ZERO_SAMPLES; ++i) {
    sensors_event_t accel, gyro, temp;
    if (mpu.getEvent(&accel, &gyro, &temp)) {
      const uint32_t now = micros();
      const float dt = (now - lastSensorSampleUs) / 1000000.0f;
      lastSensorSampleUs = now;

      if (dt > 0.0f && dt <= 0.1f) {
        constexpr float RAD_TO_DEG_FACTOR = 57.2957795f;
        const float gx = (gyro.gyro.x - gyroBiasX) * RAD_TO_DEG_FACTOR;
        const float gy = (gyro.gyro.y - gyroBiasY) * RAD_TO_DEG_FACTOR;
        const float gz = (gyro.gyro.z - gyroBiasZ) * RAD_TO_DEG_FACTOR;

        ahrs.updateIMU(
          gx, gy, gz,
          accel.acceleration.x,
          accel.acceleration.y,
          accel.acceleration.z,
          dt
        );

        // Skip the first few readings while the filter settles.
        if (i >= 30) {
          rollSum += ahrs.getRoll();
          pitchSum += ahrs.getPitch();
          ++validSamples;
        }
      }
    }
    delay(10);
  }

  if (validSamples > 0) {
    rollZero = (float)(rollSum / validSamples);
    pitchZero = (float)(pitchSum / validSamples);
    currentRoll = 0.0f;
    currentPitch = 0.0f;
    Serial.println("Gyro calibration and attitude zero complete.");
  } else {
    Serial.println("Zero calibration failed: no valid MPU6050 samples.");
  }

  lastSensorSampleUs = micros();
  lastSensorPollUs = lastSensorSampleUs;
}

void handleCalibrationButton() {
  const bool reading = digitalRead(CALIB_BUTTON);

  if (reading != lastButtonReading) {
    buttonDebounceTime = millis();
    lastButtonReading = reading;
  }

  if (millis() - buttonDebounceTime >= BUTTON_DEBOUNCE_MS &&
      reading != stableButtonState) {
    stableButtonState = reading;
    if (stableButtonState == LOW) {
      Serial.println("Calibration button pressed.");
      calibrateAndZero();
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(150);

  const uint32_t serialWaitStart = millis();
  while (!Serial && millis() - serialWaitStart < 5000) {
    delay(10);
  }

  Serial.println("=== PICO STARTED ===");

  pinMode(CALIB_BUTTON, INPUT_PULLUP);
  lastButtonReading = digitalRead(CALIB_BUTTON);
  stableButtonState = lastButtonReading;

  tft.init();
  tft.setRotation(0);
  tft.setSwapBytes(true);
  tft.fillScreen(TFT_BLACK);

  // MPU6050 initialization
  if (!beginMPU6050()) {
    Serial.println("MPU initialization failed!");
    while (true) delay(1000);
  }

  calibrateAndZero();

  dmaReady = tft.initDMA();

  Serial.println(dmaReady
    ? "TFT DMA initialized; attitude renderer will use DMA."
    : "TFT DMA init failed; using normal transfers.");

  playTataSplash();

  clockDisplay.setBrightness(5, true);
  rtc.Begin();

  if (!rtc.IsDateTimeValid()) {
    RtcDateTime compiledTime(__DATE__, __TIME__);
    rtc.SetDateTime(compiledTime);
    Serial.println("RTC time was invalid; set to sketch compilation time.");
  }

  if (!rtc.GetIsRunning()) {
    rtc.SetIsRunning(true);
  }

  lastFrameUpdate = millis();
  lastClockUpdate = millis();

  renderAttitudeFrame(0, 0);
}

void loop() {
  handleCalibrationButton();

  const uint32_t nowUs = micros();
  if (nowUs - lastSensorPollUs >= SENSOR_INTERVAL_US) {
    lastSensorPollUs = nowUs;
    float roll, pitch;

    if (readMPU6050(roll, pitch)) {
      currentRoll = roll;
      currentPitch = pitch;
    }
  }

  const uint32_t now = millis();

  if (now - lastFrameUpdate >= FRAME_INTERVAL_MS) {
    lastFrameUpdate = now;
    renderAttitudeFrame(currentRoll, currentPitch);
  }

  if (now - lastClockUpdate >= 1000) {
    lastClockUpdate = now;
    updateClockDisplay();
  }
}
