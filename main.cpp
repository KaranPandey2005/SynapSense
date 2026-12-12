#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <arduinoFFT.h>

// Red LED: LED_RED (P0.26), active low. Blue blinks while waiting for a phone.
// IMU: LSM6DS3TR-C at 0x6A on Wire1, powered from pin 15 (P1.08).
#define IMU_PWR 15
#define IMU_ADDR 0x6A
// Sensor scales for +/-8 g and +/-500 degrees per second.
#define G_PER_COUNT 0.000244f
#define DPS_PER_COUNT 0.0175f
// 64 Hz sampling: 1,000,000 us / 64 = 15625 us.
#define SAMPLE_HZ 64
#define SAMPLE_PERIOD_US 15625
// 2 s window (128 samples), checked once per second (64 samples).
#define WINDOW_SAMPLES 128
#define HOP_SAMPLES 64
// Starting thresholds; tune them with the Serial Monitor while wearing the device.
#define SHAKE_RMS_G 0.5f
#define ROTATION_RMS_DPS 50.0f
#define RHYTHM_LOW_HZ 2.0f
#define RHYTHM_HIGH_HZ 8.0f
#define ALERT_SCORE 8
#define BLINK_SAMPLES 16

BLEService alertService = BLEService("53594E50-0001-4B4C-8000-00805F9A34FB");
BLECharacteristic alertChr = BLECharacteristic("53594E50-0002-4B4C-8000-00805F9A34FB");
char alertText[] = "SEIZURE ALERT";

// Last 2 s of each axis, newest sample first.
int16_t accelX[WINDOW_SAMPLES];
int16_t accelY[WINDOW_SAMPLES];
int16_t accelZ[WINDOW_SAMPLES];
int16_t gyroX[WINDOW_SAMPLES];
int16_t gyroY[WINDOW_SAMPLES];
int16_t gyroZ[WINDOW_SAMPLES];
uint32_t sampleCount = 0;
uint32_t lastSampleUs;

float vReal[WINDOW_SAMPLES];
float vImag[WINDOW_SAMPLES];
float spectrum[WINDOW_SAMPLES / 2];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, WINDOW_SAMPLES, SAMPLE_HZ);

float shakeRms;
float rotationRms;
float rhythmHz;
uint8_t score = 0;
bool alertActive = false;
bool imuReady = false;

void SetupIO() {
  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  // High drive: a normal output pin cannot power the IMU (it stays low).
  pinMode(IMU_PWR, OUTPUT_H0H1);
  digitalWrite(IMU_PWR, HIGH);
}

bool WriteIMU(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool SetupIMU() {
  delay(50);
  Wire1.begin();
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(0x0F);  // WHO_AM_I
  if (Wire1.endTransmission(false) != 0 || Wire1.requestFrom(IMU_ADDR, 1) != 1) {
    return false;
  }
  if (Wire1.read() != 0x6A) {
    return false;
  }
  return WriteIMU(0x10, 0b01001100) &&  // Accelerometer: 104 Hz, +/-8 g
         WriteIMU(0x11, 0b01000100) &&  // Gyroscope: 104 Hz, +/-500 dps
         WriteIMU(0x12, 0b01000100);    // Hold sample bytes stable and auto-increment registers
}

void SetupBLE() {
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SynapSense");

  alertService.begin();
  alertChr.setProperties(CHR_PROPS_NOTIFY);
  alertChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  alertChr.setFixedLen(sizeof(alertText));
  alertChr.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(alertService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

void AddSample(int16_t *buffer, int16_t value) {
  for (int x = WINDOW_SAMPLES - 1; x >= 1; x--) {
    buffer[x] = buffer[x - 1];
  }
  buffer[0] = value;
}

bool ReadIMU() {
  uint8_t data[12];

  // The six gyro bytes come immediately before the six accelerometer bytes.
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(0x22);  // OUTX_L_G
  if (Wire1.endTransmission(false) != 0 || Wire1.requestFrom(IMU_ADDR, 12) != 12) {
    return false;
  }
  bool allOnes = true;
  for (int i = 0; i < 12; i++) {
    data[i] = Wire1.read();
    if (data[i] != 0xFF) {
      allOnes = false;
    }
  }
  if (allOnes) {
    return false;
  }

  AddSample(gyroX, (int16_t)((data[1] << 8) | data[0]));
  AddSample(gyroY, (int16_t)((data[3] << 8) | data[2]));
  AddSample(gyroZ, (int16_t)((data[5] << 8) | data[4]));
  AddSample(accelX, (int16_t)((data[7] << 8) | data[6]));
  AddSample(accelY, (int16_t)((data[9] << 8) | data[8]));
  AddSample(accelZ, (int16_t)((data[11] << 8) | data[10]));
  return true;
}

// Removes the axis mean (gravity), adds the axis FFT to spectrum, and
// returns the sum of squares.
float AddAxis(int16_t *buffer) {
  float mean = 0;
  float sumSquares = 0;

  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    mean += buffer[i];
  }
  mean = mean / WINDOW_SAMPLES;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    vReal[i] = buffer[i] - mean;
    vImag[i] = 0;
    sumSquares += vReal[i] * vReal[i];
  }

  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
  for (int k = 1; k < WINDOW_SAMPLES / 2; k++) {
    spectrum[k] += vReal[k] * vReal[k];
  }
  return sumSquares;
}

// Measure variation in the gyro readings after removing the average offset.
float GyroVariance(const int16_t *buffer) {
  float sum = 0.0f;
  float sumSquares = 0.0f;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    float value = buffer[i];
    sum += value;
    sumSquares += value * value;
  }
  float mean = sum / WINDOW_SAMPLES;
  float variance = sumSquares / WINDOW_SAMPLES - mean * mean;
  if (variance < 0.0f) {
    variance = 0.0f;
  }
  return variance;
}

// Require strong shaking, wrist rotation, and a main rhythm in the target band.
bool SeizureLike() {
  float sumSquares;
  int peakBin = 1;

  for (int k = 0; k < WINDOW_SAMPLES / 2; k++) {
    spectrum[k] = 0;
  }
  sumSquares = AddAxis(accelX) + AddAxis(accelY) + AddAxis(accelZ);
  for (int k = 2; k < WINDOW_SAMPLES / 2; k++) {
    if (spectrum[k] > spectrum[peakBin]) {
      peakBin = k;
    }
  }

  shakeRms = sqrt(sumSquares / WINDOW_SAMPLES) * G_PER_COUNT;
  rotationRms = sqrtf(GyroVariance(gyroX) + GyroVariance(gyroY) + GyroVariance(gyroZ)) * DPS_PER_COUNT;
  rhythmHz = peakBin * (float)SAMPLE_HZ / WINDOW_SAMPLES;
  return shakeRms >= SHAKE_RMS_G && rotationRms >= ROTATION_RMS_DPS &&
         rhythmHz >= RHYTHM_LOW_HZ && rhythmHz <= RHYTHM_HIGH_HZ;
}

// Alert when the score reaches 8. Rearm after it drops to 0.
void UpdateAlert() {
  if (SeizureLike()) {
    if (score < ALERT_SCORE) {
      score++;
    }
  } else if (score > 0) {
    score--;
  }

  if (!alertActive && score == ALERT_SCORE) {
    alertActive = true;
    if (alertChr.notifyEnabled()) {
      alertChr.notify(alertText, sizeof(alertText));
    }
    Serial.println(alertText);
  } else if (score == 0) {
    alertActive = false;
  }

  Serial.print(shakeRms, 2);
  Serial.print(" g  ");
  Serial.print(rotationRms, 1);
  Serial.print(" dps  ");
  Serial.print(rhythmHz, 1);
  Serial.print(" Hz  score ");
  Serial.println(score);
}

// Solid red during an alert, blinking red while a possible seizure is checked.
void UpdateLED() {
  if (alertActive || (score > 0 && (sampleCount / BLINK_SAMPLES) % 2)) {
    digitalWrite(LED_RED, LOW);
  } else {
    digitalWrite(LED_RED, HIGH);
  }
}

void setup() {
  Serial.begin(115200);
  SetupIO();
  imuReady = SetupIMU();
  if (!imuReady) {
    Serial.println("IMU setup failed");
  }
  SetupBLE();
  lastSampleUs = micros();
}

void ResetWindow() {
  sampleCount = 0;
  // A missing reading should not advance a pending alert or clear an active one.
  if (!alertActive) {
    score = 0;
  }
}

void loop() {
  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - lastSampleUs;
  if (imuReady && elapsedUs >= SAMPLE_PERIOD_US) {
    lastSampleUs += SAMPLE_PERIOD_US;
    if (elapsedUs >= 2 * SAMPLE_PERIOD_US) {
      // Start a fresh window after a gap to preserve the FFT's timing.
      lastSampleUs = nowUs;
      ResetWindow();
    }

    if (ReadIMU()) {
      sampleCount++;
      if (sampleCount >= WINDOW_SAMPLES && sampleCount % HOP_SAMPLES == 0) {
        UpdateAlert();
      }
    } else {
      ResetWindow();
    }
    UpdateLED();
  }
  // Give Bluetooth time to run between readings.
  delay(1);
}
