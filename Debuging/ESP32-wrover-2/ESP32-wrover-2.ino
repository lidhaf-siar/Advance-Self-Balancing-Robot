/*
 * ESP32-WROVER #2 : ROBOT BALANCING + penghindar rintangan (VL53L1X) + mata robot di LCD
 *                   + event reporter + cek perangkat I2C + servo
 *
 *  - Core 1 (loop)  : kontrol balancing (IMU -> PID -> stepper), UART dari/ke #1, servo.
 *  - Core 0 (uiTask): LCD (animasi mata), pemindaian I2C, VL53L1X, logging. Tidak mengganggu balancing.
 *  - Bus I2C dibagi lewat mutex (IMU, PCF8574, VL53L1X). Saat BALANCING, pemindaian penuh dihentikan.
 *  - #1 menyiarkan WiFi + captive portal (live cam + semua kontrol robot). Perintah dari portal
 *    diteruskan #1 ke sini lewat UART, dan telemetri/parameter dikirim balik ke #1.
 *
 * PENGHINDAR RINTANGAN (VL53L1X, hanya aktif saat sensor menghadap depan: pan/tilt servo di tengah):
 *   - Jarak aman = obsdist (default 500 mm), toleransi = obstol (default 100 mm).
 *   - Jarak < obsdist            : robot BERHENTI (perintah maju ditahan, robot diam di tempat),
 *                                  perintah mundur dari portal tetap boleh.
 *   - Jarak < obsdist - obstol   : robot MUNDUR OTOMATIS sampai jarak >= obsdist, lalu berhenti.
 *   - Mendekati rintangan, kecepatan maju dibatasi otomatis supaya sempat berhenti.
 *   - Jika VL53L1X tidak ada / datanya tidak valid / sensor sedang menoleh, robot berjalan seperti biasa.
 *
 * Protokol UART (baris teks):
 *   dari #1 : E|status|teks  H|...  S|pan|tilt  B|CAL  B|MODE|n  B|DRV|d  B|SET|key|val  B|SAVE  B|RESET  B|REQ
 *   ke #1   : T|state|pitch|pos_cm|cal|mode|imu|jarak_mm|obs   P|key=val,key=val,...
 *
 * UART (silang): #2 RX = GPIO 5 <- #1 TX = GPIO 32 ; #2 TX = GPIO 19 -> #1 RX = GPIO 33 ; GND bersama.
 * Library: LovyanGFX, VL53L1X (Pololu), FastIMU, FastAccelStepper.
 *
 * PIN STEPPER: STEP1=4, DIR1=2, STEP2=13, DIR2=12. EN DRV8825 lewat PCF8574 P0 (aktif LOW):
 * driver baru dinyalakan saat BALANCING aktif dan dimatikan di semua kondisi lain.
 */

#include <Wire.h>
#include <LovyanGFX.hpp>
#include <VL53L1X.h>
#include <Preferences.h>
#include <stdarg.h>
#include "FastIMU.h"
#include "FastAccelStepper.h"

// Tipe ini HARUS dideklarasikan sebelum fungsi mana pun, karena Arduino membuat prototipe fungsi otomatis di atas file
enum RobotState { ST_IDLE, ST_CALIBRATING, ST_WAIT_STAND, ST_BALANCING, ST_FALLEN };

// ===================== PIN & PENGATURAN TETAP =====================
const int PIN_SDA = 21, PIN_SCL = 22;
const uint8_t PCF_ADDR = 0x20;                      // P0 = EN DRV8825, P1 = LCD CS, P2 = SD CS, P3 = LCD RESET
const int PCF_BIT_DRV_EN = 0, PCF_BIT_LCD_CS = 1, PCF_BIT_SD_CS = 2, PCF_BIT_LCD_RST = 3;

const int STEP1_PIN = 4, DIR1_PIN = 2, STEP2_PIN = 13, DIR2_PIN = 12;
const bool INVERT_MOTOR_1 = false;
const bool INVERT_MOTOR_2 = false;

const int UART_RX = 5, UART_TX = 19;
const uint32_t PEER_TIMEOUT_MS = 4000;              // #1 dianggap hilang jika tidak ada data selama ini

// Servo SG90 (pan/tilt untuk sensor jarak)
const int  SERVO_PAN_PIN = 14, SERVO_TILT_PIN = 32;
const bool SERVO_PAN_INVERT = true, SERVO_TILT_INVERT = true;
const int  SERVO_PAN_MIN = 0, SERVO_PAN_MAX = 180;
const int  SERVO_TILT_MIN = 15, SERVO_TILT_MAX = 110;
const int  SERVO_US_MIN = 500, SERVO_US_MAX = 2400;
const float SERVO_SPEED_DPS = 300.0f;

// Balancing
const uint32_t CALIBRATION_MS   = 3000;
const float    CALIB_MOTION_DPS = 100.0f;
const uint32_t FALL_TIME_MS     = 100;              // miring >= batas jatuh selama ini -> jatuh
const float    START_MAX_RATE   = 40.0f;            // laju sudut maksimal saat start (deg/s)
const uint32_t STAND_HOLD_MS    = 300;
const uint32_t FALLEN_HOLD_MS   = 1500;
const uint32_t STEPPER_ACCEL    = 200000;
const float    MIN_SPEED_HZ     = 15.0f;
const float    HOLD_RELEASE_SPEED = 150.0f;         // di atas kecepatan ini titik acuan posisi ikut bergerak
const float    STEPS_PER_M      = 5093.0f;          // 1600 step/putaran, roda 10 cm
const float    STEPS_PER_MM     = STEPS_PER_M / 1000.0f;

// Penghindar rintangan
const float OBS_DECEL    = 1500.0f;                 // step/s^2: dasar batas kecepatan saat mendekati rintangan
const float OBS_PAN_FWD  = 90.0f, OBS_PAN_TOL  = 15.0f;   // sensor dianggap menghadap DEPAN jika pan dalam rentang ini
const float OBS_TILT_FWD = 90.0f, OBS_TILT_TOL = 25.0f;   // dan tilt dalam rentang ini

// Filter IMU & kalibrasi (anti-drift)
const float ALPHA_STILL     = 0.95f;   // filter komplementer saat TIDAK balancing: cepat mengikuti akselerometer
const float GYRO_GLITCH_DPS = 120.0f;  // lonjakan gyro antar-sampel melebihi ini dianggap glitch (derau/EMI)
const float GYRO_MAX_DPS    = 480.0f;  // batas bacaan gyro (range sensor +/-500)
const float BIAS_TRACK_K    = 0.0005f; // pelacakan bias gyro saat diam (IDLE / WAIT STAND)
const float BIAS_LEARN      = 0.02f;   // pembelajaran bias gyro saat BALANCING & robot diam (0 = mati)
const float BIAS_LEARN_MAX  = 2.0f;    // koreksi bias maksimal dari hasil kalibrasi (dps)
const int   CAL_MAX_SAMPLES = 800;
const float CAL_REJECT_BAND = 4.0f;    // sampel gyro yang menyimpang > ini dari median dibuang (dps)
const float CAL_MIN_KEEP    = 0.6f;    // minimal bagian sampel yang harus tersisa
// Pembacaan MPU6050 disamakan dengan kode tes yang terbukti bagus
const bool     GYRO_IN_RAD   = true;                               // FastIMU versimu mengeluarkan gyro dalam rad/s (false jika sudah deg/s)
const float    GYRO_TO_DPS   = GYRO_IN_RAD ? (180.0f / PI) : 1.0f;
const uint8_t  MPU_DLPF      = 3;                                  // register CONFIG: 3 = bandwidth ~42 Hz (0..6)
const float    INT_RATE_LPF  = 0.5f;                               // low-pass laju gyro sebelum diintegrasikan
const uint32_t I2C_CLOCK_HZ  = 400000;                             // kode tes memakai 100000; turunkan jika masih ada error baca
const float CAL_MAX_STD_DPS = 2.0f;    // derau gyro maksimal yang diterima saat kalibrasi

// LCD: true = layar menampilkan mata robot, false = dashboard diagnostik (daftar perangkat + log)
const bool LCD_EYES = true;
const int  EYE_W = 110, EYE_H = 130, EYE_R = 30;           // ukuran dasar mata (rounded rectangle)
const int  REG_W = 170, REG_H = 190;                        // area gambar per mata
const int  EYE_L_X = 35, EYE_R_X = 275, EYE_Y = 50;         // pojok kiri-atas area mata kiri / kanan
const float EYE_LOOK_X_SIGN = 1.0f, EYE_LOOK_Y_SIGN = 1.0f; // ubah ke -1 jika mata menoleh berlawanan dengan sensor

// ===================== LCD (LovyanGFX) =====================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9488 _panel;
  lgfx::Bus_SPI _bus;
public:
  LGFX() {
    {
      auto c = _bus.config();
      c.spi_host = SPI3_HOST;
      c.spi_mode = 0;
      c.freq_write = 40000000;
      c.pin_sclk = 18;
      c.pin_mosi = 23;
      c.pin_miso = -1;
      c.pin_dc = 33;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    {
      auto c = _panel.config();
      c.pin_cs = -1;             // CS lewat PCF8574
      c.pin_rst = -1;            // RESET lewat PCF8574
      c.panel_width = 320;
      c.panel_height = 480;
      c.readable = false;
      c.rgb_order = false;
      c.invert = false;
      _panel.config(c);
    }
    setPanel(&_panel);
  }
};
LGFX tft;
lgfx::LGFX_Sprite eyeSpr(&tft);

// ===================== PARAMETER BALANCING (bisa diubah dari portal) =====================
volatile float gKP        = 2000.0f;   // step/s^2 per derajat
volatile float gKD        = 250.0f;    // step/s^2 per (deg/s)
volatile float gKV        = 0.0008f;   // derajat per (step/s)
volatile float gKX        = 0.0002f;   // derajat per step (penahan posisi, 0 = mati)
volatile float gLoop      = 5000.0f;   // periode loop (mikrodetik)
volatile float gAlpha     = 0.98f;     // filter komplementer
volatile float gRateLPF   = 0.3f;      // low-pass gyro untuk suku D
volatile float gOffset    = 0.0f;      // offset sudut seimbang (deg)
volatile float gMaxTarget = 3.0f;      // batas sudut target loop kecepatan (deg)
volatile float gMaxSpeed  = 8000.0f;   // kecepatan maks (step/s)
volatile float gStartWin  = 3.0f;      // batas pitch +/- untuk mulai balancing (deg)
volatile float gFall      = 30.0f;     // batas miring jatuh (deg)
volatile float gWalkLean  = 3.5f;      // sudut condong tambahan saat maju/mundur (deg)
volatile float gWalkSpd   = 3000.0f;   // batas kecepatan saat berjalan (step/s)
volatile float gObsEn     = 1.0f;      // 1 = penghindar rintangan aktif, 0 = mati
volatile float gObsDist   = 500.0f;    // jarak aman / target (mm)
volatile float gObsTol    = 100.0f;    // toleransi (mm)
volatile float gRetSpd    = 1500.0f;   // kecepatan mundur otomatis (step/s)

struct Param {
  const char*     key;
  volatile float* ptr;
  float           defv, minv, maxv;
};

Param params[] = {
  {"kp",       &gKP,        2000.0f,  0.0f,    6000.0f},
  {"kd",       &gKD,        250.0f,   0.0f,    400.0f},
  {"kv",       &gKV,        0.0008f,  0.0f,    0.002f},
  {"kx",       &gKX,        0.0002f,  0.0f,    0.001f},
  {"loop",     &gLoop,      5000.0f,  2000.0f, 10000.0f},
  {"alpha",    &gAlpha,     0.98f,    0.90f,   0.999f},
  {"ratelpf",  &gRateLPF,   0.3f,     0.0f,    0.9f},
  {"offset",   &gOffset,    0.0f,     -5.0f,   5.0f},
  {"maxtgt",   &gMaxTarget, 3.0f,     0.0f,    10.0f},
  {"maxspd",   &gMaxSpeed,  8000.0f,  1000.0f, 15000.0f},
  {"startwin", &gStartWin,  3.0f,     1.0f,    15.0f},
  {"fall",     &gFall,      30.0f,    15.0f,   60.0f},
  {"walklean", &gWalkLean,  3.5f,     0.0f,    5.0f},
  {"walkspd",  &gWalkSpd,   3000.0f,  0.0f,    8000.0f},
  {"obsen",    &gObsEn,     1.0f,     0.0f,    1.0f},
  {"obsdist",  &gObsDist,   500.0f,   200.0f,  1500.0f},
  {"obstol",   &gObsTol,    100.0f,   20.0f,   300.0f},
  {"retspd",   &gRetSpd,    1500.0f,  300.0f,  5000.0f},
};
const int NUM_PARAMS = sizeof(params) / sizeof(params[0]);
Preferences prefs;

// ===================== STATUS #1 (untuk LCD) =====================
const char* statusName(int s) {
  switch (s) {
    case 0:  return "BOOTING BOARD #1";
    case 1:  return "WAITING CONNECTION";
    case 2:  return "CONNECTING";
    case 3:  return "BROADCASTING CAMERA";
    case 4:  return "CONNECTION LOST";
    case 5:  return "CAMERA ERROR";
    case 10: return "WAITING BOARD #1";
    case 11: return "BOARD #1 LOST";
  }
  return "UNKNOWN";
}

uint16_t statusColor(int s) {
  switch (s) {
    case 3:  return TFT_GREEN;
    case 1: case 0: case 10: return TFT_YELLOW;
    case 2:  return TFT_CYAN;
    default: return TFT_RED;
  }
}

// ===================== VARIABEL GLOBAL =====================
// --- I2C mutex ---
SemaphoreHandle_t i2cMux;
struct I2CGuard {
  I2CGuard()  { xSemaphoreTake(i2cMux, portMAX_DELAY); }
  ~I2CGuard() { xSemaphoreGive(i2cMux); }
};

// --- UART ---
HardwareSerial &Link = Serial2;
char rxLine[200];
int  rxIdx = 0;
bool peerEver = false, peerOnline = false;
uint32_t lastPeerMs = 0;
int  peerStatus = 10;
int  peerClients = 0, peerStreams = 0, peerHeapKB = 0, peerCamOk = 0;
unsigned peerFps = 0;

// --- I2C / perangkat ---
bool present[128] = {};
bool scanned = false;
volatile bool mpuOn = false, pcfOn = false, vlOn = false;
uint8_t unknownAddr[4];
int  unknownCount = 0;
uint8_t pcfShadow = 0xFF;

// --- VL53L1X ---
VL53L1X vl53;
volatile bool vlOk = false;
volatile int  distMm = -1;                 // jarak depan (mm), -1 = tidak ada data valid
volatile uint32_t lastVlMs = 0;
bool vlInitFailLogged = false;
int  vlHist[3] = {0, 0, 0};
int  vlHistN = 0;
int  vlInvalid = 0;

// --- Penghindar rintangan ---
volatile int obsMode = 0;                  // 0 nonaktif, 1 aman, 2 STOP (maju ditahan), 3 MUNDUR otomatis
bool obsLatch = false;

// --- LCD ---
volatile bool lcdOk = false;
volatile bool dirtyStatus = true, dirtyLog = true, dirtyDev = true;
int  shownStatus = -1;
uint32_t lastDevDraw = 0;

// --- Mata robot ---
struct EyeAnim { float offX, offY, wS, hS, topLid, angry, happy, cross; };
EyeAnim eye      = {0, 0, 1, 1, 0, 0, 0, 0};
EyeAnim eyeShown = {999, 999, 1, 1, 0, 0, 0, 0};
float blinkF = 1.0f, blinkShown = -1.0f;
uint16_t eyeColorShown = 0;
bool eyeSprOk = false;
uint32_t lastEyeTick = 0, lastInfoDraw = 0, blinkStart = 0, nextBlinkMs = 2500, nextIdleMs = 0;
float idleX = 0, idleY = 0;

// --- Log ---
const int LOG_LINES = 6;
char logBuf[LOG_LINES][48];
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;

// --- IMU & motor ---
MPU6050 IMU;
calData calib = {0};
AccelData accelData;
GyroData  gyroData;
uint8_t imuAddr = 0x68;
volatile bool imuOk = false;
bool imuInitFailLogged = false;
bool motorsOk = false;

FastAccelStepperEngine engine;
FastAccelStepper *stepper1 = NULL;
FastAccelStepper *stepper2 = NULL;

volatile RobotState state = ST_IDLE;
const char* ROBOT_NAMES[] = {"IDLE", "CALIBRATING", "WAIT STAND", "BALANCING", "FALLEN"};

volatile bool reqCalibrate = false;
volatile bool modeOn       = false;
volatile bool calibrated   = false;
volatile int  driveCmd     = 0;       // +1 maju, -1 mundur, 0 berhenti
volatile uint32_t driveStamp = 0;

volatile float angle = 0.0f;          // pitch (deg), + = condong depan
volatile float rate  = 0.0f;          // laju pitch (deg/s)
float accAngle  = 0.0f;
float gyroBiasX = 0.0f;
float speedCmd  = 0.0f;
float posSteps  = 0.0f;
float posRef    = 0.0f;
float rateF     = 0.0f;
volatile float posErr = 0.0f;

double   calGyroSum = 0, calAccSum = 0;
uint32_t calCount = 0, calStartMs = 0;
float calGx[CAL_MAX_SAMPLES], calAcc[CAL_MAX_SAMPLES], calTmp[CAL_MAX_SAMPLES];
int   calN = 0;
float prevGx = 0.0f, gyroBiasCal = 0.0f;
int   gyroGlitchRun = 0;
float rateInt = 0.0f;               // laju gyro (sudah di-low-pass) untuk integrasi sudut
uint32_t lastLoopUs = 0;
uint32_t standStartMs = 0, fallStartMs = 0, fallenEnterMs = 0;
bool     standTiming = false, fallTiming = false;
uint32_t lastTelem = 0, lastParamsTx = 0;

// --- Servo ---
int   panTarget = 90, tiltTarget = 90;
float panNow = 90, tiltNow = 90;
uint32_t lastServoStep = 0, lastServoCmd = 0;
bool servoLogPending = false;

// ===================== LOG =====================
void addLog(const char *fmt, ...) {
  char msg[80];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msg, sizeof(msg), fmt, ap);
  va_end(ap);

  uint32_t s = millis() / 1000;
  char line[48];
  snprintf(line, sizeof(line), "[%02u:%02u] %.32s", (unsigned)((s / 60) % 100), (unsigned)(s % 60), msg);
  Serial.println(line);

  portENTER_CRITICAL(&logMux);
  for (int i = 0; i < LOG_LINES - 1; i++) memcpy(logBuf[i], logBuf[i + 1], sizeof(logBuf[i]));
  strncpy(logBuf[LOG_LINES - 1], line, sizeof(logBuf[0]) - 1);
  logBuf[LOG_LINES - 1][sizeof(logBuf[0]) - 1] = 0;
  dirtyLog = true;
  portEXIT_CRITICAL(&logMux);
}

// ===================== I2C HELPER =====================
bool probe(uint8_t a) {
  I2CGuard g;
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

bool readReg8(uint8_t addr, uint8_t reg, uint8_t &out) {
  I2CGuard g;
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 1) != 1) return false;
  out = Wire.read();
  return true;
}

// Ubah satu bit PCF8574 (read-modify-write di dalam mutex)
bool pcfSet(int bit, int level) {
  I2CGuard g;
  if (level) pcfShadow |= (1 << bit);
  else       pcfShadow &= ~(1 << bit);
  Wire.beginTransmission(PCF_ADDR);
  Wire.write(pcfShadow);
  return Wire.endTransmission() == 0;
}

void driverEnable(bool en) {                    // EN DRV8825 aktif LOW
  pcfSet(PCF_BIT_DRV_EN, en ? 0 : 1);
}

const char* nameOf(uint8_t a) {
  if (a == 0x68 || a == 0x69) return "MPU6050";
  if (a >= 0x20 && a <= 0x27) return (a == 0x20) ? "PCF8574" : "I/O EXP";
  if (a == 0x29) return "VL53L1X";
  if (a >= 0x38 && a <= 0x3F) return "PCF8574A";
  if (a == 0x3C || a == 0x3D) return "OLED";
  if (a == 0x76 || a == 0x77) return "BME280";
  return "UNKNOWN";
}

// ===================== PARAMETER (simpan/baca) =====================
void loadParams() {
  prefs.begin("balance", true);
  for (int i = 0; i < NUM_PARAMS; i++) {
    float v = prefs.getFloat(params[i].key, params[i].defv);
    *params[i].ptr = constrain(v, params[i].minv, params[i].maxv);
  }
  prefs.end();
}

void saveParams() {
  prefs.begin("balance", false);
  for (int i = 0; i < NUM_PARAMS; i++) prefs.putFloat(params[i].key, *params[i].ptr);
  prefs.end();
}

void resetParams() {
  for (int i = 0; i < NUM_PARAMS; i++) *params[i].ptr = params[i].defv;
  prefs.begin("balance", false);
  prefs.clear();
  prefs.end();
}

void setParam(const char *key, float v) {
  for (int i = 0; i < NUM_PARAMS; i++) {
    if (!strcmp(key, params[i].key)) {
      *params[i].ptr = constrain(v, params[i].minv, params[i].maxv);
      return;
    }
  }
}

// ===================== KIRIM KE #1 =====================
void sendParams() {
  char buf[560];
  int n = snprintf(buf, sizeof(buf), "P|");
  for (int i = 0; i < NUM_PARAMS && n < (int)sizeof(buf) - 30; i++)
    n += snprintf(buf + n, sizeof(buf) - n, "%s%s=%.6f", i ? "," : "", params[i].key, (float)*params[i].ptr);
  Link.println(buf);
}

void sendTelemetry() {
  Link.printf("T|%d|%.2f|%.1f|%d|%d|%d|%d|%d\n", (int)state, (float)(angle - gOffset), (float)(posErr / STEPS_PER_M * 100.0f),
              calibrated ? 1 : 0, modeOn ? 1 : 0, imuOk ? 1 : 0, (int)distMm, (int)obsMode);
}

// ===================== SERVO =====================
void servoWriteDeg(int pin, float deg, bool inv) {
  if (inv) deg = 180.0f - deg;
  deg = constrain(deg, 0.0f, 180.0f);
  float us = SERVO_US_MIN + (SERVO_US_MAX - SERVO_US_MIN) * deg / 180.0f;
  ledcWrite(pin, (uint32_t)(us * 16384.0f / 20000.0f));   // 50 Hz, 14 bit
}

void servoBegin() {
  ledcAttach(SERVO_PAN_PIN, 50, 14);
  ledcAttach(SERVO_TILT_PIN, 50, 14);
  servoWriteDeg(SERVO_PAN_PIN, panNow, SERVO_PAN_INVERT);
  servoWriteDeg(SERVO_TILT_PIN, tiltNow, SERVO_TILT_INVERT);
}

void setServoTargets(int p, int t) {
  p = constrain(p, SERVO_PAN_MIN, SERVO_PAN_MAX);
  t = constrain(t, SERVO_TILT_MIN, SERVO_TILT_MAX);
  if (p == panTarget && t == tiltTarget) return;
  panTarget = p;
  tiltTarget = t;
  lastServoCmd = millis();
  servoLogPending = true;
  dirtyDev = true;
}

void servoUpdate() {
  uint32_t now = millis();
  if (now - lastServoStep >= 20) {
    uint32_t dt = now - lastServoStep;
    if (dt > 100) dt = 100;
    float step = SERVO_SPEED_DPS * dt / 1000.0f;
    lastServoStep = now;
    if (panNow != panTarget) {
      float d = panTarget - panNow;
      panNow = (fabsf(d) <= step) ? (float)panTarget : panNow + (d > 0 ? step : -step);
      servoWriteDeg(SERVO_PAN_PIN, panNow, SERVO_PAN_INVERT);
    }
    if (tiltNow != tiltTarget) {
      float d = tiltTarget - tiltNow;
      tiltNow = (fabsf(d) <= step) ? (float)tiltTarget : tiltNow + (d > 0 ? step : -step);
      servoWriteDeg(SERVO_TILT_PIN, tiltNow, SERVO_TILT_INVERT);
    }
  }
  if (servoLogPending && now - lastServoCmd > 600) {
    servoLogPending = false;
    addLog("servo pan %d tilt %d", panTarget, tiltTarget);
  }
}

// ===================== MOTOR =====================
void setWheel(FastAccelStepper *s, float v) {
  if (!s) return;
  float a = fabsf(v);
  if (a < MIN_SPEED_HZ) { s->stopMove(); return; }
  s->setSpeedInHz((uint32_t)a);
  s->applySpeedAcceleration();
  if (v > 0) s->runForward();
  else       s->runBackward();
}

void driveMotors(float v) {   // v > 0 = robot maju
  setWheel(stepper1, INVERT_MOTOR_1 ? -v : v);
  setWheel(stepper2, INVERT_MOTOR_2 ? -v : v);
}

void stopMotorsNow() {
  if (stepper1) stepper1->forceStop();
  if (stepper2) stepper2->forceStop();
}

// ===================== IMU =====================
bool imuInit(uint8_t addr) {
  I2CGuard g;
  if (IMU.init(calib, addr) != 0) return false;
  // Urutan sama dengan kode tes: TANPA setGyroRange (pakai default FastIMU), lalu atur DLPF
  IMU.setAccelRange(2);
  Wire.beginTransmission(addr);
  Wire.write(0x1A);                // register CONFIG (DLPF)
  Wire.write(MPU_DLPF);
  Wire.endTransmission();
  IMU.update();
  IMU.getAccel(&accelData);
  angle = atan2f(-accelData.accelY, accelData.accelZ) * 180.0f / PI;
  return true;
}

void readIMU(float dt) {
  {
    I2CGuard g;
    IMU.update();
    IMU.getAccel(&accelData);
    IMU.getGyro(&gyroData);
    gyroData.gyroX *= GYRO_TO_DPS;   // semua perhitungan di bawah memakai derajat/detik
    gyroData.gyroY *= GYRO_TO_DPS;
    gyroData.gyroZ *= GYRO_TO_DPS;
  }
  // X = poros roda, Y = depan, Z = atas. Condong depan -> accelY negatif.
  accAngle = atan2f(-accelData.accelY, accelData.accelZ) * 180.0f / PI;

  if (state == ST_CALIBRATING) { prevGx = gyroData.gyroX; return; }

  // 1) Tolak glitch gyro: lonjakan mendadak antar-sampel (derau/EMI) tidak boleh ikut terintegrasi
  float gx = gyroData.gyroX;
  if (fabsf(gx - prevGx) > GYRO_GLITCH_DPS && gyroGlitchRun < 3) { gyroGlitchRun++; gx = prevGx; }
  else gyroGlitchRun = 0;
  gx = constrain(gx, -GYRO_MAX_DPS, GYRO_MAX_DPS);
  prevGx = gx;

  // 2) Saat robot diam (rebah / dipegang berdiri): lacak bias gyro pelan-pelan (sensor memanas -> bias bergeser)
  if ((state == ST_IDLE || state == ST_WAIT_STAND) && fabsf(gx - gyroBiasX) < 1.0f) {
    gyroBiasX += BIAS_TRACK_K * (gx - gyroBiasX);
    gyroBiasCal = gyroBiasX;
  }

  if (dt > 0.1f) dt = 0.1f;
  float r = -(gx - gyroBiasX);
  rate = r;
  rateInt = INT_RATE_LPF * rateInt + (1.0f - INT_RATE_LPF) * r;   // seperti kode tes: rate di-LPF lalu diintegrasikan

  // 3) Tidak balancing: filter cepat (selalu sinkron dengan akselerometer saat diangkat).
  //    Balancing: percaya gyro (gAlpha) + koreksi bias pelan saat robot praktis diam.
  float a = (state == ST_BALANCING) ? gAlpha : ALPHA_STILL;
  if (state == ST_BALANCING && BIAS_LEARN > 0.0f && fabsf(speedCmd) < 300.0f && fabsf(r) < 15.0f) {
    float e = accAngle - angle;
    gyroBiasX += BIAS_LEARN * e * dt;
    gyroBiasX = constrain(gyroBiasX, gyroBiasCal - BIAS_LEARN_MAX, gyroBiasCal + BIAS_LEARN_MAX);
  }
  angle = a * (angle + rateInt * dt) + (1.0f - a) * accAngle;
}

// ===================== PENGHINDAR RINTANGAN =====================
// obsMode: 0 = nonaktif (sensor tidak ada/tidak menghadap depan/dimatikan), 1 = aman,
//          2 = STOP (jarak < obsdist: maju ditahan), 3 = MUNDUR otomatis (jarak < obsdist - obstol)
void updateObstacle() {
  bool sensorForward = fabsf(panNow - OBS_PAN_FWD) <= OBS_PAN_TOL && fabsf(tiltNow - OBS_TILT_FWD) <= OBS_TILT_TOL;
  bool fresh = vlOk && (millis() - lastVlMs) < 600;
  int d = distMm;

  if (gObsEn < 0.5f || !fresh || !sensorForward) { obsMode = 0; obsLatch = false; return; }
  if (d < 0) { obsMode = 1; obsLatch = false; return; }      // tidak ada objek terdeteksi -> aman

  float stopD = gObsDist, tol = gObsTol;
  if (state != ST_BALANCING)  obsLatch = false;
  else if (obsLatch)          { if (d >= stopD) obsLatch = false; }
  else if (d < stopD - tol)   obsLatch = true;

  obsMode = obsLatch ? 3 : ((d < stopD) ? 2 : 1);
}

// ===================== STATE MACHINE ROBOT =====================
void enterState(RobotState s) {
  state = s;
  driveCmd = 0;
  standTiming = false;
  fallTiming = false;
  obsLatch = false;

  switch (s) {
    case ST_IDLE:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      break;
    case ST_CALIBRATING:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      calGyroSum = 0; calAccSum = 0; calCount = 0; calN = 0;
      calStartMs = millis();
      break;
    case ST_WAIT_STAND:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      break;
    case ST_BALANCING:
      speedCmd = 0;
      posSteps = 0; posRef = 0; posErr = 0;
      rateF = rate;
      driverEnable(true);
      break;
    case ST_FALLEN:
      stopMotorsNow(); speedCmd = 0; driverEnable(false);
      fallenEnterMs = millis();
      break;
  }
  addLog("robot: %s", ROBOT_NAMES[(int)s]);
}

int cmpFloat(const void *a, const void *b) {
  float x = *(const float *)a, y = *(const float *)b;
  return (x > y) - (x < y);
}

// Kalibrasi tahan spike: bias = rata-rata sampel di sekitar MEDIAN (spike dibuang, bukan mengulang kalibrasi).
// Ditolak jika robot bergerak / sensor terlalu berisik, dengan pesan jelas di log.
void finishCalibration() {
  int n = calN;
  memcpy(calTmp, calGx, n * sizeof(float));
  qsort(calTmp, n, sizeof(float), cmpFloat);
  float med = calTmp[n / 2];

  double sg = 0, sa = 0;
  int kept = 0;
  for (int i = 0; i < n; i++) {
    if (fabsf(calGx[i] - med) <= CAL_REJECT_BAND) { sg += calGx[i]; sa += calAcc[i]; kept++; }
  }
  if (kept < (int)(CAL_MIN_KEEP * n)) {
    addLog("cal FAILED: robot moved %d/%d", kept, n);
    calibrated = false;
    enterState(ST_IDLE);
    return;
  }
  float bias = (float)(sg / kept);
  double v = 0;
  for (int i = 0; i < n; i++) {
    if (fabsf(calGx[i] - med) <= CAL_REJECT_BAND) { float d = calGx[i] - bias; v += d * d; }
  }
  float sd = sqrtf((float)(v / kept));
  if (sd > CAL_MAX_STD_DPS || fabsf(bias) > 10.0f) {
    addLog("cal FAILED: noisy sd=%.1f b=%.1f", sd, bias);
    calibrated = false;
    enterState(ST_IDLE);
    return;
  }

  gyroBiasX = bias;
  gyroBiasCal = bias;
  prevGx = bias;
  angle = (float)(sa / kept);
  rate = 0;
  calibrated = true;
  addLog("cal OK b%.2f sd%.2f k%d/%d", bias, sd, kept, n);
  enterState(ST_IDLE);
}

void runCalibration() {
  // Kumpulkan SEMUA sampel selama 3 detik tanpa syarat gerak.
  // Motion check dihapus karena spike noise/EMI dari kamera & WiFi
  // sering me-reset timer tanpa henti sehingga kalibrasi tidak pernah selesai.
  if (calN < CAL_MAX_SAMPLES) {
    calGx[calN] = gyroData.gyroX;
    calAcc[calN] = accAngle;
    calN++;
  }
  calCount++;

  if (millis() - calStartMs >= CALIBRATION_MS && calCount > 50) {
    finishCalibration();
  }
}

void runWaitStand() {
  float err = angle - gOffset;
  // Tegak, diam, DAN filter sudah sinkron dengan akselerometer (cegah mulai balancing dengan sudut yang masih salah)
  bool upright = (fabsf(err) < gStartWin) && (fabsf(rate) < START_MAX_RATE) && (fabsf(angle - accAngle) < 2.0f);
  if (upright) {
    if (!standTiming) { standTiming = true; standStartMs = millis(); }
    else if (millis() - standStartMs >= STAND_HOLD_MS) enterState(ST_BALANCING);
  } else {
    standTiming = false;
  }
}

void runBalancing(float dt) {
  float kp = gKP, kd = gKD, kv = gKV;
  float maxTgt = gMaxTarget, maxSpd = gMaxSpeed;
  float err = angle - gOffset;

  if (fabsf(err) >= gFall) {
    if (!fallTiming) { fallTiming = true; fallStartMs = millis(); }
    else if (millis() - fallStartMs >= FALL_TIME_MS) { enterState(ST_FALLEN); return; }
  } else {
    fallTiming = false;
  }

  // Perintah dari portal (berhenti otomatis jika tidak diperbarui > 400 ms)
  int dir = (millis() - driveStamp < 400) ? (int)driveCmd : 0;

  // Penghindar rintangan memodifikasi perintah jalan
  float capF = gWalkSpd, capB = gWalkSpd;   // batas kecepatan maju / mundur untuk condong jalan
  float brake = 0.0f;                       // condong mundur untuk mengerem
  int om = obsMode;
  int d = distMm;
  if (om == 3) {                            // MUNDUR otomatis, perintah maju diabaikan
    dir = -1;
    capB = gRetSpd;
  } else if (om == 2) {                     // STOP: maju ditahan (diam di tempat), mundur tetap boleh
    if (dir > 0) dir = 0;
    if (speedCmd > 100.0f) brake = 0.7f * gWalkLean;
  } else if (om == 1 && d >= 0) {           // aman, tapi batasi kecepatan maju makin dekat rintangan
    float margin = (float)d - gObsDist;
    if (margin < 0.0f) margin = 0.0f;
    float vlim = sqrtf(2.0f * OBS_DECEL * margin * STEPS_PER_MM);
    if (vlim < capF) capF = vlim;
    if (speedCmd > vlim + 150.0f) brake = 0.5f * gWalkLean;
  }

  float lean = 0.0f;
  if (dir > 0 && speedCmd < capF)       lean = gWalkLean;
  else if (dir < 0 && -speedCmd < capB) lean = -gWalkLean;
  if (brake > 0.0f && lean >= 0.0f) lean = -brake;

  // Penahan posisi
  posSteps += speedCmd * dt;
  if (dir != 0 || fabsf(speedCmd) > HOLD_RELEASE_SPEED) posRef = posSteps;
  float posErrSteps = posSteps - posRef;
  posErr = posErrSteps;

  float hold = constrain(-kv * speedCmd - gKX * posErrSteps, -maxTgt, maxTgt);
  float targetAngle = hold + lean;

  float lp = gRateLPF;
  rateF = lp * rateF + (1.0f - lp) * rate;
  float accel = kp * (err - targetAngle) + kd * rateF;   // step/s^2

  speedCmd += accel * dt;
  speedCmd = constrain(speedCmd, -maxSpd, maxSpd);
  driveMotors(speedCmd);
}

void setModeRequest(bool on) {
  if (!on) {
    if (modeOn) addLog("mode OFF");
    modeOn = false;
    return;
  }
  if (state == ST_CALIBRATING) { addLog("mode rejected: calibrating"); return; }
  if (!imuOk)      { addLog("mode rejected: IMU missing"); return; }
  if (!motorsOk)   { addLog("mode rejected: stepper error"); return; }
  if (!calibrated) { addLog("mode rejected: calibrate first"); return; }
  if (!modeOn) addLog("mode ON");
  modeOn = true;
}

void balanceStep() {
  uint32_t nowUs = micros();
  uint32_t loopUs = (uint32_t)gLoop;
  if (nowUs - lastLoopUs < loopUs) return;
  float dt = (nowUs - lastLoopUs) * 1e-6f;
  lastLoopUs = nowUs;

  updateObstacle();

  if (reqCalibrate) {
    reqCalibrate = false;
    if (imuOk) { modeOn = false; enterState(ST_CALIBRATING); }
    else addLog("calibrate rejected: IMU missing");
  }

  // IMU hilang -> hentikan semuanya
  if (!imuOk) {
    if (state != ST_IDLE) { modeOn = false; calibrated = false; enterState(ST_IDLE); }
    return;
  }

  if (state != ST_CALIBRATING) {
    if (!modeOn && state != ST_IDLE)      enterState(ST_IDLE);
    else if (modeOn && state == ST_IDLE)  enterState(ST_WAIT_STAND);
  }

  readIMU(dt);

  switch (state) {
    case ST_IDLE:
      break;
    case ST_CALIBRATING:
      runCalibration();
      if (state == ST_CALIBRATING && millis() - calStartMs > 10000) {
        addLog("calibration timeout, force exit");
        enterState(ST_IDLE);
      }
      break;
    case ST_WAIT_STAND:
      runWaitStand();
      break;
    case ST_BALANCING:
      runBalancing(dt);
      break;
    case ST_FALLEN:
      if (millis() - fallenEnterMs >= FALLEN_HOLD_MS) enterState(ST_WAIT_STAND);
      break;
  }
}

// ===================== VL53L1X =====================
bool startVL() {
  I2CGuard g;
  vl53.setBus(&Wire);
  vl53.setTimeout(100);
  if (!vl53.init()) return false;
  vl53.setDistanceMode(VL53L1X::Long);
  vl53.setMeasurementTimingBudget(50000);
  vl53.startContinuous(50);
  lastVlMs = millis();
  vlHistN = 0;
  vlInvalid = 0;
  return true;
}

// Median 3 sampel; baru dianggap "tidak ada data" setelah 5 bacaan tidak valid berturut-turut
void vlUpdate() {
  if (!vlOk) return;
  I2CGuard g;
  if (vl53.dataReady()) {
    vl53.read(false);
    lastVlMs = millis();
    int st = (int)vl53.ranging_data.range_status;
    // valid: RangeValid (0), RangeValidMinRangeClipped (3, objek sangat dekat), RangeValidNoWrapCheckFail (6)
    bool valid = (st == (int)VL53L1X::RangeValid || st == 3 || st == 6);
    if (valid) {
      vlInvalid = 0;
      vlHist[2] = vlHist[1];
      vlHist[1] = vlHist[0];
      vlHist[0] = (int)vl53.ranging_data.range_mm;
      if (vlHistN < 3) vlHistN++;
      if (vlHistN < 3) {
        distMm = vlHist[0];
      } else {
        int a = vlHist[0], b = vlHist[1], c = vlHist[2];
        int mx = max(a, b), mn = min(a, b);
        distMm = max(mn, min(mx, c));
      }
    } else if (++vlInvalid >= 5) {
      distMm = -1;
      vlHistN = 0;
    }
  } else if (millis() - lastVlMs > 1500) {
    distMm = -1;
    vlHistN = 0;
  }
}

// ===================== PEMINDAIAN I2C =====================
void updatePresence(uint8_t a, bool ok) {
  if (ok != present[a]) {
    present[a] = ok;
    addLog("I2C 0x%02X %s %s", a, nameOf(a), ok ? "FOUND" : "LOST");
  }
}

void scanBus(bool full) {
  if (full) {
    int found = 0;
    unknownCount = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
      bool ok = probe(a);
      updatePresence(a, ok);
      if (ok) {
        found++;
        if (a != 0x68 && a != 0x69 && a != 0x20 && a != 0x29 && unknownCount < 4) unknownAddr[unknownCount++] = a;
      }
    }
    if (!scanned) { scanned = true; addLog("I2C scan: %d device(s)", found); }
  } else {
    static const uint8_t keys[] = {0x68, 0x69, 0x20, 0x29};   // pemeriksaan ringan saat BALANCING
    for (uint8_t i = 0; i < sizeof(keys); i++) updatePresence(keys[i], probe(keys[i]));
  }

  mpuOn = present[0x68] || present[0x69];
  imuAddr = present[0x68] ? 0x68 : 0x69;
  pcfOn = present[PCF_ADDR];
  vlOn  = present[0x29];

  bool busy = (state == ST_BALANCING);

  // IMU
  if (mpuOn && !imuOk && !busy) {
    if (imuInit(imuAddr)) { imuOk = true; imuInitFailLogged = false; addLog("IMU ready"); }
    else if (!imuInitFailLogged) { imuInitFailLogged = true; addLog("IMU init FAILED"); }
  } else if (!mpuOn && imuOk) {
    imuOk = false;
    addLog("IMU lost");
  }

  // VL53L1X
  if (vlOn && !vlOk && !busy) {
    if (startVL()) { vlOk = true; vlInitFailLogged = false; addLog("VL53L1X ranging started"); }
    else if (!vlInitFailLogged) { vlInitFailLogged = true; addLog("VL53L1X init FAILED"); }
  } else if (!vlOn && vlOk) {
    vlOk = false;
    distMm = -1;
  }
  dirtyDev = true;
}

// ===================== LCD: UMUM =====================
void putText(int x, int y, uint8_t size, uint16_t fg, uint16_t bg, int width, const char *fmt, ...) {
  char raw[96], out[96];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(raw, sizeof(raw), fmt, ap);
  va_end(ap);
  snprintf(out, sizeof(out), "%-*.*s", width, width, raw);
  tft.setTextSize(size);
  tft.setTextColor(fg, bg);
  tft.setCursor(x, y);
  tft.print(out);
}

int effectiveStatus() {
  if (!peerEver) return 10;
  if (!peerOnline) return 11;
  return peerStatus;
}

// ===================== LCD: MATA ROBOT =====================
uint16_t C565(uint8_t r, uint8_t g, uint8_t b) { return tft.color565(r, g, b); }

void drawEye(lgfx::LGFXBase *g, int ox, int oy, bool rightEye, uint16_t col) {
  float w = EYE_W * eye.wS;
  float h = EYE_H * eye.hS * blinkF;
  if (h < 6.0f) h = 6.0f;
  int iw = (int)w, ih = (int)h;
  int cx = ox + REG_W / 2 + (int)eye.offX;
  int cy = oy + REG_H / 2 + (int)eye.offY;
  int x = cx - iw / 2, y = cy - ih / 2;

  if (eye.cross > 0.5f) {                       // mata silang (jatuh)
    int x2 = x + iw, y2 = y + ih;
    for (int t = -4; t <= 4; t++) {
      g->drawLine(x + t, y, x2 + t, y2, col);
      g->drawLine(x2 + t, y, x + t, y2, col);
    }
    return;
  }

  int r = EYE_R;
  if (r > ih / 2) r = ih / 2;
  if (r > iw / 2) r = iw / 2;
  g->fillRoundRect(x, y, iw, ih, r, col);

  if (eye.topLid > 0.01f)                       // mengantuk: kelopak atas turun
    g->fillRect(x - 1, y - 1, iw + 2, (int)(ih * eye.topLid) + 1, TFT_BLACK);

  if (eye.angry > 0.01f) {                      // marah: sudut dalam kelopak atas miring ke bawah
    int s = (int)(ih * 0.55f * eye.angry);
    if (!rightEye) g->fillTriangle(x - 1, y - 1, x + iw + 1, y - 1, x + iw + 1, y + s);
    else           g->fillTriangle(x - 1, y - 1, x + iw + 1, y - 1, x - 1, y + s);
  }

  if (eye.happy > 0.01f) {                      // senang: kelopak bawah melengkung ke atas
    int rad = (int)(iw * 0.62f);
    int cut = (int)(ih * 0.40f * eye.happy);
    g->fillCircle(cx, y + ih - cut + rad, rad, TFT_BLACK);
  }
}

void renderEyes(uint16_t col) {
  for (int s = 0; s < 2; s++) {
    int rx = s ? EYE_R_X : EYE_L_X;
    if (eyeSprOk) {
      eyeSpr.fillScreen(TFT_BLACK);
      drawEye(&eyeSpr, 0, 0, s == 1, col);
      eyeSpr.pushSprite(&tft, rx, EYE_Y);
    } else {                                    // cadangan tanpa sprite (bisa berkedip)
      tft.fillRect(rx, EYE_Y, REG_W, REG_H, TFT_BLACK);
      drawEye(&tft, rx, EYE_Y, s == 1, col);
    }
  }
}

void smoothTo(float &a, float b, float k) {
  a += (b - a) * k;
  if (fabsf(a - b) < 0.12f) a = b;
}

void eyesTick(uint32_t now) {
  if (now - lastEyeTick < 33) return;
  lastEyeTick = now;

  RobotState rs = state;
  int om = obsMode;

  // 1) Ekspresi menurut keadaan robot
  EyeAnim t = {0, 0, 1, 1, 0, 0, 0, 0};
  uint16_t col = C565(0, 200, 255);             // normal: cyan
  bool allowBlink = true;
  if (rs == ST_FALLEN) {
    t.cross = 1; col = C565(255, 60, 60); allowBlink = false;
  } else if (rs == ST_BALANCING && (om == 2 || om == 3)) {
    t.angry = 1; t.hS = 0.85f; col = C565(255, 70, 40);          // ada rintangan: marah/waspada
  } else if (rs == ST_BALANCING) {
    t.happy = 1; col = C565(0, 230, 120);                        // seimbang: senang
  } else if (rs == ST_CALIBRATING) {
    t.topLid = 0.5f; t.hS = 0.9f; col = C565(255, 170, 0);       // kalibrasi: mengantuk
  } else if (rs == ST_WAIT_STAND) {
    t.hS = 1.12f; t.wS = 0.92f; col = C565(255, 230, 0);         // menunggu berdiri: mata melebar
  } else if (!imuOk) {
    t.topLid = 0.35f; col = C565(150, 150, 150);                 // sensor IMU tidak ada: lesu
  }

  // 2) Arah pandang mengikuti sensor jarak (servo) + gerakan acak halus
  if (now >= nextIdleMs) {
    idleX = (float)random(-8, 9);
    idleY = (float)random(-5, 6);
    nextIdleMs = now + random(1200, 3500);
  }
  float lookX = EYE_LOOK_X_SIGN * (panNow - 90.0f) / 90.0f * 28.0f;
  float lookY = EYE_LOOK_Y_SIGN * (tiltNow - 90.0f) / 45.0f * 20.0f;
  if (t.cross < 0.5f) {
    t.offX += lookX + idleX;
    t.offY += lookY + idleY + (rs == ST_WAIT_STAND ? -8.0f : 0.0f);
  }
  t.offX = constrain(t.offX, -28.0f, 28.0f);
  t.offY = constrain(t.offY, -20.0f, 20.0f);

  // 3) Berkedip
  if (allowBlink) {
    if (blinkStart == 0 && now >= nextBlinkMs) blinkStart = now;
    if (blinkStart != 0) {
      float u = (now - blinkStart) / 220.0f;
      if (u >= 1.0f) {
        blinkStart = 0;
        blinkF = 1.0f;
        nextBlinkMs = now + random(2200, 6000);
      } else {
        blinkF = 1.0f - 0.92f * sinf(PI * u);
      }
    } else {
      blinkF = 1.0f;
    }
  } else {
    blinkF = 1.0f;
    blinkStart = 0;
  }

  // 4) Halus menuju target
  smoothTo(eye.offX, t.offX, 0.30f);
  smoothTo(eye.offY, t.offY, 0.30f);
  smoothTo(eye.wS, t.wS, 0.30f);
  smoothTo(eye.hS, t.hS, 0.30f);
  smoothTo(eye.topLid, t.topLid, 0.30f);
  smoothTo(eye.angry, t.angry, 0.30f);
  smoothTo(eye.happy, t.happy, 0.30f);
  eye.cross = t.cross;

  // 5) Gambar hanya jika ada perubahan
  bool changed = fabsf(eye.offX - eyeShown.offX) > 0.4f || fabsf(eye.offY - eyeShown.offY) > 0.4f ||
                 fabsf(eye.wS - eyeShown.wS) > 0.004f || fabsf(eye.hS - eyeShown.hS) > 0.004f ||
                 fabsf(eye.topLid - eyeShown.topLid) > 0.01f || fabsf(eye.angry - eyeShown.angry) > 0.01f ||
                 fabsf(eye.happy - eyeShown.happy) > 0.01f || eye.cross != eyeShown.cross ||
                 fabsf(blinkF - blinkShown) > 0.01f || col != eyeColorShown;
  if (!changed) return;
  renderEyes(col);
  eyeShown = eye;
  blinkShown = blinkF;
  eyeColorShown = col;
}

void drawEyeInfo() {
  RobotState rs = state;
  uint16_t c = (rs == ST_BALANCING) ? TFT_GREEN : (rs == ST_FALLEN) ? TFT_RED :
               (rs == ST_CALIBRATING) ? TFT_CYAN : (rs == ST_WAIT_STAND) ? TFT_YELLOW : TFT_WHITE;
  putText(6, 7, 2, c, TFT_NAVY, 12, "%s", ROBOT_NAMES[(int)rs]);

  int d = distMm;
  if (d >= 0) putText(160, 7, 2, TFT_WHITE, TFT_NAVY, 11, "D:%4d MM", d);
  else        putText(160, 7, 2, TFT_LIGHTGREY, TFT_NAVY, 11, "D: --- MM");

  int om = obsMode;
  static const char *OBS_TXT[] = {"OBS:OFF", "OBS:CLEAR", "OBS:STOP", "OBS:BACK"};
  uint16_t oc = (om == 3) ? TFT_RED : (om == 2) ? TFT_ORANGE : (om == 1) ? TFT_GREEN : TFT_DARKGREY;
  putText(300, 7, 2, oc, TFT_NAVY, 15, "%s", OBS_TXT[om]);

  int s = effectiveStatus();
  shownStatus = s;
  putText(6, 252, 2, statusColor(s), TFT_BLACK, 40, "#1: %s", statusName(s));

  char last[48];
  portENTER_CRITICAL(&logMux);
  strncpy(last, logBuf[LOG_LINES - 1], sizeof(last));
  portEXIT_CRITICAL(&logMux);
  last[sizeof(last) - 1] = 0;
  putText(0, 274, 2, TFT_YELLOW, TFT_BLACK, 40, "%s", last);

  putText(6, 296, 2, TFT_LIGHTGREY, TFT_BLACK, 40, "MPU:%s PCF:%s VL:%s CAM:%s",
          imuOk ? "OK" : "X", pcfOn ? "OK" : "X", vlOk ? "OK" : "X", (peerOnline && peerCamOk) ? "OK" : "X");
}

// ===================== LCD: DASHBOARD DIAGNOSTIK (LCD_EYES = false) =====================
void drawFrame() {
  tft.fillScreen(TFT_BLACK);
  tft.fillRect(0, 0, 480, 24, TFT_NAVY);
  putText(6, 4, 2, TFT_WHITE, TFT_NAVY, 17, "EVENT REPORTER #2");
  putText(8, 32, 2, TFT_DARKGREY, TFT_BLACK, 10, "STATUS");
  tft.drawFastHLine(0, 196, 480, TFT_DARKGREY);
}

void drawTitle() {
  RobotState rs = state;
  uint16_t c = (rs == ST_BALANCING) ? TFT_GREEN : (rs == ST_FALLEN) ? TFT_RED :
               (rs == ST_CALIBRATING) ? TFT_CYAN : (rs == ST_WAIT_STAND) ? TFT_YELLOW : TFT_WHITE;
  putText(214, 4, 2, c, TFT_NAVY, 13, "%s", ROBOT_NAMES[(int)rs]);
  uint32_t s = millis() / 1000;
  putText(380, 4, 2, TFT_WHITE, TFT_NAVY, 8, "%02u:%02u:%02u", (unsigned)(s / 3600 % 100), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
}

void drawStatus() {
  int s = effectiveStatus();
  shownStatus = s;
  putText(8, 52, 3, statusColor(s), TFT_BLACK, 26, "%s", statusName(s));
}

void drawDevices() {
  bool mpu = imuOk;
  putText(8, 96, 2, mpu ? TFT_GREEN : TFT_RED, TFT_BLACK, 19, "MPU6050 : %s", mpu ? "OK" : (mpuOn ? "INIT FAIL" : "NOT FOUND"));
  putText(8, 116, 2, pcfOn ? TFT_GREEN : TFT_RED, TFT_BLACK, 19, "PCF8574 : %s", pcfOn ? "OK" : "NOT FOUND");
  int d = distMm;
  if (!vlOn)       putText(8, 136, 2, TFT_RED, TFT_BLACK, 19, "VL53L1X : NOT FOUND");
  else if (d >= 0) putText(8, 136, 2, TFT_GREEN, TFT_BLACK, 19, "VL53L1X : %d MM", d);
  else             putText(8, 136, 2, TFT_YELLOW, TFT_BLACK, 19, "VL53L1X : OK (-)");
  if (unknownCount == 0) {
    putText(8, 156, 2, TFT_DARKGREY, TFT_BLACK, 19, "OTHER   : -");
  } else {
    char b[40] = "";
    for (int i = 0; i < unknownCount && i < 2; i++) {
      char t[8];
      snprintf(t, sizeof(t), "%s0x%02X", i ? " " : "", unknownAddr[i]);
      strncat(b, t, sizeof(b) - strlen(b) - 1);
    }
    putText(8, 156, 2, TFT_ORANGE, TFT_BLACK, 19, "OTHER   : %s", b);
  }
  putText(8, 176, 2, TFT_CYAN, TFT_BLACK, 19, "SERVO   : P%03d T%03d", panTarget, tiltTarget);

  const char *u = !peerEver ? "WAITING" : (peerOnline ? "ONLINE" : "OFFLINE");
  uint16_t uc = !peerEver ? TFT_YELLOW : (peerOnline ? TFT_GREEN : TFT_RED);
  putText(250, 96, 2, uc, TFT_BLACK, 19, "#1 UART : %s", u);
  putText(250, 116, 2, TFT_WHITE, TFT_BLACK, 19, "CLIENTS : %d", peerOnline ? peerClients : 0);
  putText(250, 136, 2, TFT_WHITE, TFT_BLACK, 19, "FPS     : %u", peerOnline ? peerFps : 0);
  putText(250, 156, 2, (peerOnline && peerCamOk) ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK, 19, "CAMERA  : %s",
          !peerOnline ? "-" : (peerCamOk ? "OK" : "ERROR"));
  if (imuOk) putText(250, 176, 2, TFT_WHITE, TFT_BLACK, 19, "PITCH   : %+.1f", (float)(angle - gOffset));
  else       putText(250, 176, 2, TFT_DARKGREY, TFT_BLACK, 19, "PITCH   : -");
}

void drawLog() {
  char local[LOG_LINES][48];
  portENTER_CRITICAL(&logMux);
  memcpy(local, logBuf, sizeof(local));
  portEXIT_CRITICAL(&logMux);
  for (int i = 0; i < LOG_LINES; i++) {
    uint16_t c = (i == LOG_LINES - 1) ? TFT_YELLOW : TFT_LIGHTGREY;
    putText(0, 202 + i * 19, 2, c, TFT_BLACK, 40, "%s", local[i]);
  }
}

// ===================== LCD: START & UPDATE =====================
void startLCD() {
  pcfSet(PCF_BIT_SD_CS, 1);
  pcfSet(PCF_BIT_LCD_CS, 0);        // LCD terpilih terus
  pcfSet(PCF_BIT_LCD_RST, 0);
  delay(20);
  pcfSet(PCF_BIT_LCD_RST, 1);
  delay(150);
  tft.init();
  tft.setRotation(3);               // landscape, tidak terbalik
  lcdOk = true;

  if (LCD_EYES) {
    tft.fillScreen(TFT_BLACK);
    tft.fillRect(0, 0, 480, 30, TFT_NAVY);
    if (!eyeSprOk) {
      eyeSpr.setColorDepth(16);
      eyeSprOk = (eyeSpr.createSprite(REG_W, REG_H) != nullptr);
      if (!eyeSprOk) addLog("eye sprite alloc FAILED");
    }
    eyeShown.offX = 999;            // paksa gambar ulang mata
    drawEyeInfo();
  } else {
    drawFrame();
    drawTitle();
    drawStatus();
    drawDevices();
    drawLog();
  }
  addLog("LCD ready");
}

void lcdUpdate() {
  if (!lcdOk) return;
  uint32_t now = millis();

  if (LCD_EYES) {
    eyesTick(now);
    if (dirtyLog || dirtyStatus || dirtyDev || effectiveStatus() != shownStatus || now - lastInfoDraw >= 400) {
      dirtyLog = false; dirtyStatus = false; dirtyDev = false;
      lastInfoDraw = now;
      drawEyeInfo();
    }
    return;
  }

  if (effectiveStatus() != shownStatus || dirtyStatus) { dirtyStatus = false; drawStatus(); }
  if (dirtyLog) { dirtyLog = false; drawLog(); }
  if (dirtyDev || now - lastDevDraw >= 500) {
    dirtyDev = false;
    lastDevDraw = now;
    drawDevices();
    drawTitle();
  }
}

// ===================== UART DARI #1 =====================
void markPeerAlive() {
  lastPeerMs = millis();
  if (!peerEver) {
    peerEver = true;
    peerOnline = true;
    addLog("board #1 detected (UART)");
    sendParams();
  } else if (!peerOnline) {
    peerOnline = true;
    addLog("board #1 back online");
    sendParams();
  }
  dirtyStatus = true;
}

void handleBalanceCmd(char *cmd) {
  if (!strncmp(cmd, "CAL", 3)) {
    reqCalibrate = true;
  } else if (!strncmp(cmd, "MODE|", 5)) {
    setModeRequest(cmd[5] == '1');
  } else if (!strncmp(cmd, "DRV|", 4)) {
    int d = atoi(cmd + 4);
    driveCmd = (d > 0) ? 1 : (d < 0 ? -1 : 0);
    driveStamp = millis();
  } else if (!strncmp(cmd, "SET|", 4)) {
    char *k = cmd + 4;
    char *sep = strchr(k, '|');
    if (sep) { *sep = 0; setParam(k, atof(sep + 1)); }
  } else if (!strncmp(cmd, "SAVE", 4)) {
    saveParams();
    sendParams();
    addLog("params saved");
  } else if (!strncmp(cmd, "RESET", 5)) {
    resetParams();
    sendParams();
    addLog("params reset to default");
  } else if (!strncmp(cmd, "REQ", 3)) {
    sendParams();
  }
}

void handleLine(char *line) {
  if (line[0] == 'E' && line[1] == '|') {
    char *p = line + 2;
    char *sep = strchr(p, '|');
    if (!sep) return;
    *sep = 0;
    peerStatus = atoi(p);
    markPeerAlive();
    addLog("#1 %s", sep + 1);
    dirtyStatus = true;
  } else if (line[0] == 'H' && line[1] == '|') {
    int st, cl, sm, cam;
    unsigned fp, heap;
    if (sscanf(line, "H|%d|%d|%d|%u|%u|%d", &st, &cl, &sm, &fp, &heap, &cam) == 6) {
      markPeerAlive();
      peerStatus = st; peerClients = cl; peerStreams = sm; peerFps = fp; peerHeapKB = heap; peerCamOk = cam;
    }
  } else if (line[0] == 'S' && line[1] == '|') {
    int p, t;
    if (sscanf(line, "S|%d|%d", &p, &t) == 2) {
      markPeerAlive();
      setServoTargets(p, t);
    }
  } else if (line[0] == 'B' && line[1] == '|') {
    markPeerAlive();
    handleBalanceCmd(line + 2);
  }
}

void uartPoll() {
  while (Link.available()) {
    char c = Link.read();
    if (c == '\n') {
      rxLine[rxIdx] = 0;
      if (rxIdx > 0) handleLine(rxLine);
      rxIdx = 0;
    } else if (c != '\r') {
      if (rxIdx < (int)sizeof(rxLine) - 1) rxIdx++, rxLine[rxIdx - 1] = c;
      else rxIdx = 0;
    }
  }

  if (peerOnline && millis() - lastPeerMs > PEER_TIMEOUT_MS) {
    peerOnline = false;
    addLog("board #1 LOST (no UART data)");
    dirtyStatus = true;
  }
}

// ===================== TASK UI (core 0) =====================
void uiTask(void *) {
  uint32_t lastScan = millis();
  for (;;) {
    uint32_t now = millis();
    bool busy = (state == ST_BALANCING);

    if (now - lastScan >= 2000) {
      lastScan = now;
      scanBus(!busy);           // saat BALANCING hanya pemeriksaan ringan
    }
    if (pcfOn && !lcdOk) startLCD();
    if (!pcfOn && lcdOk) { lcdOk = false; addLog("LCD off: PCF8574 lost"); }

    vlUpdate();
    lcdUpdate();
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n##### ROBOT + EVENT REPORTER #2 #####");
  memset(logBuf, 0, sizeof(logBuf));

  i2cMux = xSemaphoreCreateMutex();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);

  loadParams();

  // Driver motor mati dulu (EN HIGH lewat PCF8574)
  pcfSet(PCF_BIT_DRV_EN, 1);

  // Stepper
  engine.init();
  stepper1 = engine.stepperConnectToPin(STEP1_PIN);
  stepper2 = engine.stepperConnectToPin(STEP2_PIN);
  if (stepper1 && stepper2) {
    stepper1->setDirectionPin(DIR1_PIN);
    stepper2->setDirectionPin(DIR2_PIN);
    stepper1->setAcceleration(STEPPER_ACCEL);
    stepper2->setAcceleration(STEPPER_ACCEL);
    motorsOk = true;
  }

  Link.setRxBufferSize(1024);
  Link.setTxBufferSize(512);
  Link.begin(115200, SERIAL_8N1, UART_RX, UART_TX);
  servoBegin();

  addLog("board #2 boot");
  if (!motorsOk) addLog("stepper init FAILED");
  scanBus(true);

  xTaskCreatePinnedToCore(uiTask, "ui", 10240, NULL, 1, NULL, 0);

  enterState(ST_IDLE);
  lastLoopUs = micros();
}

void loop() {
  uartPoll();
  servoUpdate();

  uint32_t now = millis();
  if (now - lastTelem >= 200) { lastTelem = now; sendTelemetry(); }
  if (now - lastParamsTx >= 5000) { lastParamsTx = now; if (peerOnline) sendParams(); }

  balanceStep();
}