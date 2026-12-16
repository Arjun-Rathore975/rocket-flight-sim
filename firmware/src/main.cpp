// Flight computer firmware — Stages 0 to 3
// Board: ESP32-S3-DevKitC-1
//
// STAGE 0: blink the on-board RGB LED and print over USB serial (toolchain check)
// STAGE 1: scan the I2C bus, then read all three sensors and print them at 10 Hz
// STAGE 2: log all sensors at 50 Hz as CSV for noise/bias analysis in MATLAB
// STAGE 3: run the Kalman filter ON the ESP32 at 100 Hz (barometer read in its own
//          FreeRTOS task on the other core), log raw inputs + filter outputs so
//          MATLAB can replay the same inputs and check the port is exact
//
//   STAGE 3 + TILT=1 ("stage 3b"): same filter, but the accelerometer is first
//          rotated into the world frame using a gyro attitude estimate
//          (quaternion), so tilting the board no longer fools the altitude
//
// Choose the stage in platformio.ini (build_flags = -D STAGE=0, 1, 2 or 3,
// plus -D TILT=1 for stage 3b).
// Serial goes over the native port labelled "USB" (ARDUINO_USB_CDC_ON_BOOT=1 in platformio.ini).
// The board waits up to 10 s after reset for the Serial Monitor to connect.

#include <Arduino.h>

#ifndef STAGE
#define STAGE 1
#endif
#ifndef TILT
#define TILT 0
#endif

static const unsigned long BAUD = 921600;   // must match monitor_speed in platformio.ini

// ======================================================================
#if STAGE == 0
// ======================================================================

void setup() {
  Serial.begin(BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 10000) delay(10);   // wait up to 10 s for the monitor
  delay(500);
  Serial.println("Hello from the flight computer! Stage 0 OK.");
}

void loop() {
  static uint32_t n = 0;
#ifdef RGB_BUILTIN
  neopixelWrite(RGB_BUILTIN, 0, 40, 0);   // green
  delay(250);
  neopixelWrite(RGB_BUILTIN, 0, 0, 0);    // off
  delay(250);
#else
  delay(500);
#endif
  Serial.printf("hello %lu  (uptime %lu ms)\n", (unsigned long)n++, (unsigned long)millis());
}

// ======================================================================
#else   // STAGES 1, 2 and 3 share the sensor code
// ======================================================================

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP3XX.h>
#include <Adafruit_ADXL375.h>
#include <BMI088.h>   // Seeed Grove BMI088 library

// ---- Pin map (write this in your notes) ----
// 3V3 -> VCC/VIN of every sensor, GND -> GND
// GPIO 8 -> SDA, GPIO 9 -> SCL : BMI088 and ADXL375 (bus "Wire")
// GPIO 4 -> SDA, GPIO 5 -> SCL : BMP390 (second bus "Wire1")
// Two buses only because each ESP32 pin can take one female jumper until we have
// male-male jumpers for a shared breadboard bus. The ESP32-S3 has two I2C
// controllers, so this costs nothing. Later everything can share 8/9 again.
static const int PIN_SDA  = 8;
static const int PIN_SCL  = 9;
static const int PIN_SDA2 = 4;
static const int PIN_SCL2 = 5;

static const float G = 9.80665f;

Adafruit_BMP3XX  bmp;
Adafruit_ADXL375 adxl(12345);
BMI088           bmi088(BMI088_ACC_ADDRESS, BMI088_GYRO_ADDRESS);

bool haveBmp = false, haveAdxl = false, haveBmi = false;
float p0 = 0;   // pressure at power-up = zero altitude (Pa)

// Altitude above the power-up point, from the standard atmosphere
float altitudeFromPressure(float p) {
  return 44330.0f * (1.0f - powf(p / p0, 0.190295f));
}

void scanBus(TwoWire& bus, const char* name) {
  Serial.printf("# Scanning I2C bus %s...\n", name);
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    bus.beginTransmission(addr);
    if (bus.endTransmission() == 0) {
      Serial.printf("#   found device at 0x%02X", addr);
      if (addr == 0x76 || addr == 0x77) Serial.print("  (BMP390)");
      if (addr == 0x53 || addr == 0x1D) Serial.print("  (ADXL375)");
      if (addr == 0x18 || addr == 0x19) Serial.print("  (BMI088 accel)");
      if (addr == 0x68 || addr == 0x69) Serial.print("  (BMI088 gyro)");
      Serial.println();
      found++;
    }
  }
  Serial.printf("# %d device(s) found on %s.\n", found, name);
}

void scanI2C() {
  scanBus(Wire,  "Wire  (GPIO 8/9)");
  scanBus(Wire1, "Wire1 (GPIO 4/5)");
}

void setupBmp() {
  haveBmp = bmp.begin_I2C(0x77, &Wire1) || bmp.begin_I2C(0x76, &Wire1);
  if (!haveBmp) { Serial.println("# BMP390: NOT FOUND"); return; }
  // 4x pressure oversampling: ~10 ms per reading, so 50 Hz logging keeps up.
  // These are the settings we'll fly with, so the noise we measure is the noise the filter sees.
  bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
  bmp.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
  bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_DISABLE);   // no hidden smoothing: the Kalman filter does that

  float sum = 0; int n = 0;
  for (int i = 0; i < 25; i++) {
    if (bmp.performReading() && i >= 5) { sum += bmp.pressure; n++; }   // skip the first few
    delay(25);
  }
  p0 = sum / n;
  Serial.printf("# BMP390: OK, reference pressure %.1f Pa\n", p0);
}

void setupAdxl() {
  haveAdxl = adxl.begin(0x53) || adxl.begin(0x1D);
  Serial.println(haveAdxl ? "# ADXL375: OK" : "# ADXL375: NOT FOUND");
}

// The Seeed library's defaults are wrong for a rocket:
//   accel +-6 g   -> a motor like the H128W pushes ~25 g, so it would CLIP at launch
//   gyro 532 Hz bandwidth -> lets high-frequency noise and vibration straight through
// so after every initialize() we set flight values.
void bmiFlightConfig() {
  bmi088.initialize();                       // wakes both chips (accel starts in suspend)
  delay(5);
  bmi088.setAccScaleRange(RANGE_24G);        // full BMI088 range
  bmi088.setAccOutputDataRate(ODR_400);      // 400 Hz, ~145 Hz bandwidth; we read at 100 Hz
  bmi088.setGyroScaleRange(RANGE_2000);      // rockets can spin fast
  bmi088.setGyroOutputDataRate(ODR_400_BW_47);  // 47 Hz bandwidth: far less noise
  delay(5);
}

// Raw register helpers on the BMI088 bus (Wire), used for reset + diagnosis.
static void bmiWrite(uint8_t dev, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dev); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
static int bmiRead(uint8_t dev, uint8_t reg) {
  Wire.beginTransmission(dev); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((int)dev, 1) != 1) return -2;
  return Wire.read();
}

void setupBmi() {
  // Soft-reset both chips first: clears a "stuck" state left by a power glitch.
  bmiWrite(0x19, 0x7E, 0xB6);   // accel soft reset
  bmiWrite(0x69, 0x14, 0xB6);   // gyro soft reset
  delay(50);
  bmiRead(0x19, 0x00);          // dummy read after accel reset
  bmiFlightConfig();
  delay(50);
  int accId = bmiRead(0x19, 0x00), gyrId = bmiRead(0x69, 0x00);
  haveBmi = (accId == 0x1E && gyrId == 0x0F);
  if (haveBmi) Serial.println("# BMI088: OK");
  else Serial.printf("# BMI088: NOT FOUND (accel id 0x%02X want 0x1E, gyro id 0x%02X want 0x0F)\n",
                     accId & 0xFF, gyrId & 0xFF);
}

// One full set of readings. Accelerations in m/s^2, gyro in deg/s.
struct Sample {
  float alt, press, temp;
  float hx, hy, hz;          // ADXL375
  float ax, ay, az;          // BMI088 accel
  float gx, gy, gz;          // BMI088 gyro
};

Sample readAll() {
  Sample s;
  s.alt = s.press = s.temp = NAN;
  if (haveBmp && bmp.performReading()) {
    s.press = bmp.pressure;
    s.temp  = bmp.temperature;
    s.alt   = altitudeFromPressure(s.press);
  }
  s.hx = s.hy = s.hz = NAN;
  if (haveAdxl) {
    sensors_event_t e;
    adxl.getEvent(&e);                       // library returns m/s^2
    s.hx = e.acceleration.x; s.hy = e.acceleration.y; s.hz = e.acceleration.z;
  }
  s.ax = s.ay = s.az = s.gx = s.gy = s.gz = NAN;
  if (haveBmi) {
    float x, y, z;
    bmi088.getAcceleration(&x, &y, &z);      // Seeed library returns mg
    s.ax = x * G / 1000.0f; s.ay = y * G / 1000.0f; s.az = z * G / 1000.0f;
    bmi088.getGyroscope(&s.gx, &s.gy, &s.gz);   // deg/s
  }
  return s;
}

#if STAGE == 3
void stage3Setup();
#endif

void setup() {
  Serial.begin(BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 10000) delay(10);   // wait up to 10 s for the monitor
  delay(500);
#if STAGE == 1
  Serial.println("\n# === Flight computer — Stage 1: sensor bring-up ===");
#elif STAGE == 2
  Serial.println("\n# === Flight computer — Stage 2: noise logging ===");
#else
  Serial.println("\n# === Flight computer — Stage 3: Kalman filter on the ESP32 ===");
#endif

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);   // 400 kHz fast-mode I2C
  Wire1.begin(PIN_SDA2, PIN_SCL2);
  Wire1.setClock(400000);

  scanI2C();
  // Some chips (the BMI088 especially) can miss the very first request after power-up,
  // so try each missing sensor up to 5 times before giving up.
  for (int attempt = 0; attempt < 5 && !(haveBmp && haveBmi); attempt++) {
    if (!haveBmp)  setupBmp();
    if (!haveAdxl) setupAdxl();
    if (!haveBmi)  setupBmi();
    if (!(haveBmp && haveBmi)) delay(200);
  }

#if STAGE == 2
  Serial.println("# Keep the board flat and completely still. Logging starts in 3 s.");
  delay(3000);
#endif
#if STAGE == 3
  stage3Setup();
#else
  Serial.println("t_ms,alt_m,press_Pa,temp_C,"
                 "adxl_x,adxl_y,adxl_z,"
                 "bmi_ax,bmi_ay,bmi_az,"
                 "gyro_x_dps,gyro_y_dps,gyro_z_dps");
#endif
}

void printSample(uint32_t t, const Sample& s) {
  Serial.printf("%lu,%.3f,%.2f,%.2f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f\n",
                (unsigned long)t, s.alt, s.press, s.temp,
                s.hx, s.hy, s.hz, s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
}

#if STAGE == 1
void loop() {
  // Every 5 s: re-scan the bus and retry any sensor that wasn't found.
  // (Over the native USB port the start-up messages are easy to miss, and this
  //  also lets you plug a sensor in while the board is running.)
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 5000) {
    lastStatus = millis();
    scanI2C();
    if (!haveBmp)  setupBmp();
    if (!haveAdxl) setupAdxl();
    if (!haveBmi)  setupBmi();
    Serial.printf("# status: BMP390 %s | ADXL375 %s | BMI088 %s\n",
                  haveBmp ? "OK" : "missing", haveAdxl ? "OK" : "missing", haveBmi ? "OK" : "missing");
  }
  static uint32_t next = 0;
  if (millis() < next) return;   // 10 Hz, easy to read by eye
  next = millis() + 100;
  printSample(millis(), readAll());
}
#elif STAGE == 2
void loop() {
  // 50 Hz. Stage 3 replaces this with a proper hardware timer at 100 Hz.
  static uint32_t next = millis();
  static uint32_t lastStatus = 0;
  if (millis() - lastStatus > 10000) {     // one '#' line every 10 s (the MATLAB script skips these)
    lastStatus = millis();
    if (!haveBmi) setupBmi();              // retry a missing sensor (only costs time while it's missing)
    if (!haveBmp) setupBmp();
    Serial.printf("# status: BMP390 %s | ADXL375 %s | BMI088 %s\n",
                  haveBmp ? "OK" : "missing", haveAdxl ? "OK" : "missing", haveBmi ? "OK" : "missing");
    next = millis();                       // don't try to "catch up" after the pause
  }
  if ((int32_t)(millis() - next) < 0) return;
  next += 20;
  uint32_t t = millis();
  printSample(t, readAll());
}

#else   // STAGE 3
// ======================================================================
// Stage 3: the Phase 2 Kalman filter, running on the flight computer.
//
//  core 1 (loop):     every 10 ms  read BMI088 Z accel -> PREDICT
//                                  if a new baro sample arrived -> UPDATE
//  core 0 (baroTask): read BMP390 as fast as it converts (~50 Hz) on its own
//                     I2C bus (Wire1), hand the newest altitude to the loop
//
// The barometer read blocks for ~10 ms while the chip converts. Doing it in its
// own task on the other core means the 100 Hz filter loop never waits for it.
// ======================================================================

// Filter tuning (from the Stage 2 bench measurements)
static const float DT      = 0.01f;    // s, 100 Hz
static const float Q_ACC   = 0.10f;    // m/s^2, process noise on the accelerometer input.
                                       // Bench noise is 0.012; 0.10 leaves room for hand
                                       // movement and vibration in this desk test.
static const float R_BARO  = 0.17f * 0.17f;   // m^2, measured baro noise^2
static const float Q_BIAS  = 0.05f;    // m/s^2 per sqrt(s): how fast the accel offset may drift

static float accBias = 0;               // m/s^2, measured on start-up (board still)

// Newest barometer sample, written by baroTask (core 0), read by loop (core 1)
static portMUX_TYPE baroMux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    baroAlt = NAN;
static volatile uint32_t baroSeq = 0;

void baroTask(void*) {
  for (;;) {
    if (bmp.performReading()) {          // blocks ~10 ms while the chip converts
      float a = altitudeFromPressure(bmp.pressure);
      taskENTER_CRITICAL(&baroMux);
      baroAlt = a;
      baroSeq = baroSeq + 1;
      taskEXIT_CRITICAL(&baroMux);
    }
    vTaskDelay(1);                       // let other core-0 tasks breathe
  }
}

// ---- 3-state Kalman filter: x = [altitude; velocity; accel bias] ----
// The bias state soaks up any slow accelerometer offset - a tilted board,
// temperature drift, or a start-up bias that was measured a bit wrong. The
// barometer slowly teaches the filter what that offset is. Without it, a
// few-degree tilt (7 deg ~ -0.07 m/s^2, 30 deg ~ -1.3 m/s^2) makes the
// altitude run away, because the baro alone can't pull a constant force back.
static float kh = 0, kv = 0, kb = 0;              // state
static float P[3][3] = {{1, 0, 0}, {0, 0.1f, 0}, {0, 0, 0.25f}};  // covariance

void kfPredict(float u) {                // u = measured vertical accel (m/s^2), gravity removed
  const float a = u - kb;                // best guess of the true acceleration
  kh += DT * kv + 0.5f * DT * DT * a;
  kv += DT * a;
  // P = F P F' + Q,  F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1]
  const float F[3][3] = {{1, DT, -0.5f * DT * DT}, {0, 1, -DT}, {0, 0, 1}};
  float FP[3][3], N[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      FP[i][j] = F[i][0] * P[0][j] + F[i][1] * P[1][j] + F[i][2] * P[2][j];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      N[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
  // Q = q_acc^2 * B B' (B = [dt^2/2; dt; 0]) + bias random walk on the last state
  const float q2 = Q_ACC * Q_ACC, b0 = 0.5f * DT * DT, b1 = DT;
  N[0][0] += q2 * b0 * b0;  N[0][1] += q2 * b0 * b1;
  N[1][0] += q2 * b1 * b0;  N[1][1] += q2 * b1 * b1;
  N[2][2] += Q_BIAS * Q_BIAS * DT;
  memcpy(P, N, sizeof(P));
}

void kfUpdate(float z) {                 // z = barometer altitude (m), H = [1 0 0]
  const float S = P[0][0] + R_BARO;
  const float K[3] = {P[0][0] / S, P[1][0] / S, P[2][0] / S};
  const float y = z - kh;                // innovation: baro vs prediction
  kh += K[0] * y;  kv += K[1] * y;  kb += K[2] * y;
  float N[3][3];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      N[i][j] = P[i][j] - K[i] * P[0][j];   // (I - K H) P
  memcpy(P, N, sizeof(P));
}

float readAccZ() {                       // BMI088 Z, m/s^2 (NAN = accel dropped out)
  float ax, ay, az;
  bmi088.getAcceleration(&ax, &ay, &az); // mg
  // Exactly 0,0,0 means the accel chip lost power for a moment (loose wire)
  // and came back in its power-on SUSPEND mode. The gyro wakes up by itself,
  // the accel doesn't, so it answers on I2C but reports zeros forever.
  if (ax == 0 && ay == 0 && az == 0) return NAN;
  return az * G / 1000.0f;
}


#if TILT
// ---- Stage 3b: attitude (which way is up?) from the gyro -----------------
// q rotates body -> world (world z = up). On the pad the accelerometer only
// feels gravity, so it tells us which way is up and the gyro's own bias.
// After that the gyro tracks every rotation. While the board is "quiet"
// (|accel| ~ 1 g), a small correction (Mahony filter) pulls the estimate back
// towards the accelerometer's "up", which cancels slow gyro drift.
// In flight the motor pushes far more than 1 g, so the correction switches
// itself off and the gyro alone carries the attitude - exactly Phase 2d.
static const float KP_ATT   = 0.5f;     // rad/s per unit error: correction strength
static const float QUIET    = 0.5f;     // m/s^2: | |a| - g | below this = trust accel
static float qw = 1, qx = 0, qy = 0, qz = 0;   // attitude quaternion
static float gbx = 0, gby = 0, gbz = 0;        // gyro bias, rad/s

bool readImu(float a[3], float w[3]) {   // accel m/s^2, gyro rad/s (false = accel dropped out)
  float ax, ay, az, gx, gy, gz;
  bmi088.getAcceleration(&ax, &ay, &az); // mg
  bmi088.getGyroscope(&gx, &gy, &gz);    // deg/s
  if (ax == 0 && ay == 0 && az == 0) return false;   // accel came back in suspend mode
  a[0] = ax * G / 1000.0f;  a[1] = ay * G / 1000.0f;  a[2] = az * G / 1000.0f;
  const float D2R = 0.017453292f;
  w[0] = gx * D2R;  w[1] = gy * D2R;  w[2] = gz * D2R;
  return true;
}

void quatFromUp(const float f[3]) {      // q that turns the measured "up" (body) onto world +z
  float n = sqrtf(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]);
  float ux = f[0]/n, uy = f[1]/n, uz = f[2]/n;
  // axis = u x z = (uy, -ux, 0), cos(angle) = uz
  qw = 1 + uz;  qx = uy;  qy = -ux;  qz = 0;
  if (qw < 1e-6f) { qw = 0; qx = 1; qy = 0; qz = 0; }   // upside down
  n = sqrtf(qw*qw + qx*qx + qy*qy + qz*qz);
  qw /= n; qx /= n; qy /= n; qz /= n;
}

void rotToWorld(const float v[3], float o[3]) {   // o = R(q) v
  o[0] = (1 - 2*(qy*qy + qz*qz))*v[0] + 2*(qx*qy - qw*qz)*v[1] + 2*(qx*qz + qw*qy)*v[2];
  o[1] = 2*(qx*qy + qw*qz)*v[0] + (1 - 2*(qx*qx + qz*qz))*v[1] + 2*(qy*qz - qw*qx)*v[2];
  o[2] = 2*(qx*qz - qw*qy)*v[0] + 2*(qy*qz + qw*qx)*v[1] + (1 - 2*(qx*qx + qy*qy))*v[2];
}

// One 10 ms attitude step. Returns true if the accelerometer correction was used.
bool attitudeStep(const float a[3], const float w[3]) {
  float wx = w[0] - gbx, wy = w[1] - gby, wz = w[2] - gbz;
  float an = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
  bool quiet = fabsf(an - G) < QUIET;
  if (quiet) {
    // estimated "up" in body = third row of R(q)
    float vx = 2*(qx*qz - qw*qy), vy = 2*(qy*qz + qw*qx), vz = 1 - 2*(qx*qx + qy*qy);
    float mx = a[0]/an, my = a[1]/an, mz = a[2]/an;          // measured "up"
    wx += KP_ATT * (my*vz - mz*vy);                          // e = m x v
    wy += KP_ATT * (mz*vx - mx*vz);
    wz += KP_ATT * (mx*vy - my*vx);
  }
  // q = q * exp(w dt / 2)  (small-angle form, then renormalise)
  float hx = 0.5f*DT*wx, hy = 0.5f*DT*wy, hz = 0.5f*DT*wz;
  float nw = qw - qx*hx - qy*hy - qz*hz;
  float nx = qx + qw*hx + qy*hz - qz*hy;
  float ny = qy + qw*hy + qz*hx - qx*hz;
  float nz = qz + qw*hz + qx*hy - qy*hx;
  float n = sqrtf(nw*nw + nx*nx + ny*ny + nz*nz);
  qw = nw/n; qx = nx/n; qy = ny/n; qz = nz/n;
  return quiet;
}
#endif

void stage3Setup() {
  // Don't give up: keep re-scanning every 2 s so wires can be fixed with the monitor open.
  while (!haveBmp || !haveBmi) {
    Serial.println("# Stage 3 needs both BMP390 and BMI088. Fix the wiring - retrying in 2 s...");
    delay(2000);
    scanI2C();
    if (!haveBmp) setupBmp();
    if (!haveBmi) setupBmi();
  }
#if TILT
  Serial.println("# Keep the board still (any angle): measuring 'up' and gyro bias for 2 s...");
  delay(1000);
  // Quality gate: only accept a calibration where the gyro is clean and the board is still.
  // A healthy BMI088 gyro has ~0.002 rad/s noise; a flaky I2C link shows up as zeros or big noise.
  double sa[3], sg[3], sg2[3], sa2[3]; int n = 0, gZeros = 0;
  bool good = false;
  for (int attempt = 1; !good; attempt++) {
    for (int k = 0; k < 3; k++) { sa[k] = sg[k] = sg2[k] = sa2[k] = 0; }
    n = 0; gZeros = 0;
    for (int i = 0; i < 200; i++) {
      float acc[3], gyr[3];
      if (readImu(acc, gyr)) {
        if (gyr[0] == 0 && gyr[1] == 0 && gyr[2] == 0) gZeros++;
        else {
          for (int k = 0; k < 3; k++) {
            sa[k] += acc[k]; sg[k] += gyr[k];
            sa2[k] += (double)acc[k]*acc[k]; sg2[k] += (double)gyr[k]*gyr[k];
          }
          n++;
        }
      }
      delay(10);
    }
    float gStd = 0, aStd = 0;
    if (n > 1) for (int k = 0; k < 3; k++) {
      gStd = fmaxf(gStd, sqrtf(fmaxf(0, sg2[k]/n - (sg[k]/n)*(sg[k]/n))));
      aStd = fmaxf(aStd, sqrtf(fmaxf(0, sa2[k]/n - (sa[k]/n)*(sa[k]/n))));
    }
    good = (n >= 150 && gZeros <= 5 && gStd < 0.02f && aStd < 0.15f);
    Serial.printf("# calibration try %d: %d good samples, %d gyro zeros, gyro noise %.4f rad/s (want <0.02), accel noise %.3f m/s^2 (want <0.15) -> %s\n",
                  attempt, n, gZeros, gStd, aStd, good ? "OK" : "REJECTED");
    if (!good) {
      if (gZeros > 5 || gStd >= 0.02f)
        Serial.println("#   gyro data is bad: unplug USB, re-seat the BMI088 wires (red/black/white 8/yellow 9), plug back in");
      if (aStd >= 0.15f) Serial.println("#   board moved: keep it completely still");
      bmiFlightConfig(); delay(500);
    }
  }
  float f0[3] = {(float)(sa[0]/n), (float)(sa[1]/n), (float)(sa[2]/n)};
  gbx = sg[0]/n;  gby = sg[1]/n;  gbz = sg[2]/n;
  quatFromUp(f0);
  accBias = sqrtf(f0[0]*f0[0] + f0[1]*f0[1] + f0[2]*f0[2]) - G;   // |a| at rest minus 1 g
  float tilt0 = acosf(fminf(1, fmaxf(-1, 1 - 2*(qx*qx + qy*qy)))) * 57.29578f;

  xTaskCreatePinnedToCore(baroTask, "baro", 4096, nullptr, 1, nullptr, 0);

  Serial.printf("# STAGE3B accBias=%.6f Q_ACC=%.4f Q_BIAS=%.4f R_BARO=%.6f DT=%.3f KP_ATT=%.3f QUIET=%.3f\n",
                accBias, Q_ACC, Q_BIAS, R_BARO, DT, KP_ATT, QUIET);
  Serial.printf("# q0=%.8f,%.8f,%.8f,%.8f gyroBias=%.8f,%.8f,%.8f tilt0=%.2f\n",
                qw, qx, qy, qz, gbx, gby, gbz, tilt0);
  Serial.println("t_us,ax,ay,az,gx,gy,gz,baro_alt,tilt_deg,a_vert,quiet,kf_h,kf_v,kf_b,kf_sigma_h,loop_us");
}
#else
  Serial.println("# Keep the board flat and still: measuring accelerometer bias for 2 s...");
  delay(1000);
  double sum = 0; int n = 0;
  for (int attempt = 0; attempt < 5 && n < 150; attempt++) {
    sum = 0; n = 0;
    for (int i = 0; i < 200; i++) {
      float a = readAccZ();
      if (!isnan(a)) { sum += a; n++; }
      delay(10);
    }
    if (n < 150) {                       // accel asleep: wake it and measure again
      Serial.println("# BMI088 accel reads zero - waking it up and measuring again");
      bmiFlightConfig(); delay(100);
    }
  }
  if (n < 150) {
    Serial.println("# BMI088 accel not responding. Check its wires and reset.");
    while (true) delay(1000);
  }
  accBias = (float)(sum / n) - G;        // whatever isn't 1 g is bias (board flat, Z up)

  xTaskCreatePinnedToCore(baroTask, "baro", 4096, nullptr, 1, nullptr, 0);

  Serial.printf("# accBias=%.5f Q_ACC=%.4f Q_BIAS=%.4f R_BARO=%.6f DT=%.3f\n", accBias, Q_ACC, Q_BIAS, R_BARO, DT);
  Serial.println("t_us,accZ,baro_alt,kf_h,kf_v,kf_b,kf_sigma_h,loop_us");
}
#endif

void loop() {
  static uint32_t next = micros();
  static uint32_t lastSeq = 0, maxLoop = 0, lastStatus = 0, samples = 0;
  static uint32_t accDrops = 0, lastWake = 0;
  static uint32_t gyroDrops = 0, gyroZeroRun = 0;

  // Fixed 100 Hz: wait for the next 10 ms tick (busy-wait = microsecond timing)
  while ((int32_t)(micros() - next) < 0) { }
  uint32_t tStart = micros();
  next += 10000;

#if TILT
  float acc[3], gyr[3], fw[3] = {NAN, NAN, NAN};
  float aVert = NAN;  bool quiet = false;
  bool ok = readImu(acc, gyr);
  if (!ok) {
    accDrops++;
    kfPredict(0.0f);                     // coast; attitude also coasts (no gyro step)
    for (int k = 0; k < 3; k++) { acc[k] = NAN; gyr[k] = NAN; }
    if (millis() - lastWake > 200) {
      lastWake = millis();
      bmiFlightConfig();
      Serial.printf("# BMI088 accel dropped out (loose wire?) - woke it up again (%lu)\n",
                    (unsigned long)accDrops);
      next = micros() + 10000;
    }
  } else {
    // Gyro dropout: a live gyro always has a little noise, so 10 samples in a row
    // of exactly 0,0,0 (100 ms) means it has gone to sleep. Wake it up again.
    if (gyr[0] == 0 && gyr[1] == 0 && gyr[2] == 0) gyroZeroRun++; else gyroZeroRun = 0;
    if (gyroZeroRun >= 10 && millis() - lastWake > 200) {
      lastWake = millis();
      gyroDrops++;
      bmiFlightConfig();
      Serial.printf("# BMI088 gyro stuck at zero (loose wire?) - woke it up again (%lu)\n",
                    (unsigned long)gyroDrops);
      next = micros() + 10000;
    }
    quiet = attitudeStep(acc, gyr);
    rotToWorld(acc, fw);                 // accelerometer reading in the world frame
    aVert = fw[2] - G - accBias;         // true vertical acceleration
    kfPredict(aVert);
  }
  float tiltDeg = acosf(fminf(1, fmaxf(-1, 1 - 2*(qx*qx + qy*qy)))) * 57.29578f;
#else
  float accZ = readAccZ();
  if (isnan(accZ)) {
    // Accel dropped out: coast on the model (no accel input) and let the
    // baro keep the estimate honest, then wake the accel up again.
    accDrops++;
    kfPredict(0.0f);
    if (millis() - lastWake > 200) {
      lastWake = millis();
      bmiFlightConfig();
      Serial.printf("# BMI088 accel dropped out (loose wire?) - woke it up again (%lu)\n",
                    (unsigned long)accDrops);
      next = micros() + 10000;           // initialize() takes a few ms: restart the tick clock
    }
  } else {
    kfPredict(accZ - accBias - G);
  }
#endif

  float z = NAN;
  taskENTER_CRITICAL(&baroMux);
  uint32_t seq = baroSeq;
  if (seq != lastSeq) z = baroAlt;
  taskEXIT_CRITICAL(&baroMux);
  if (seq != lastSeq) { lastSeq = seq; kfUpdate(z); }

  uint32_t loopUs = micros() - tStart;   // time spent on sensors + filter this tick
  if (loopUs > maxLoop) maxLoop = loopUs;
  samples++;

#if TILT
  Serial.printf("%lu,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.4f,%.3f,%.5f,%d,%.4f,%.4f,%.4f,%.4f,%lu\n",
                (unsigned long)tStart, acc[0], acc[1], acc[2], gyr[0], gyr[1], gyr[2], z,
                tiltDeg, aVert, quiet ? 1 : 0, kh, kv, kb, sqrtf(P[0][0]), (unsigned long)loopUs);
#else
  Serial.printf("%lu,%.5f,%.4f,%.4f,%.4f,%.4f,%.4f,%lu\n",
                (unsigned long)tStart, accZ, z, kh, kv, kb, sqrtf(P[0][0]), (unsigned long)loopUs);
#endif

  if (millis() - lastStatus > 10000) {
    lastStatus = millis();
#if TILT
    Serial.printf("# status: %lu samples, worst loop %lu us of 10000 us budget, %lu accel dropouts, %lu gyro dropouts\n",
                  (unsigned long)samples, (unsigned long)maxLoop, (unsigned long)accDrops, (unsigned long)gyroDrops);
#else
    Serial.printf("# status: %lu samples, worst loop %lu us of 10000 us budget, %lu accel dropouts\n",
                  (unsigned long)samples, (unsigned long)maxLoop, (unsigned long)accDrops);
#endif
  }
}
#endif

#endif
